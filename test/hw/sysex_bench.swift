// sysex_bench.swift — times the MD-7 SysEx protocol over USB MIDI (card commands).
//
// macOS only (CoreMIDI). Build and run with the MD-7 connected, USB MIDI on:
//   swiftc -O test/hw/sysex_bench.swift -o /tmp/sysex_bench && /tmp/sysex_bench [MB]
//
// Measures HELLO, PING round trips, then READ (device → host) and WRITE_CHUNK
// (host → device, to the SD card) with 1, 2 and 4 requests in flight. Rates are
// raw payload bytes per second, before SysEx packing. It writes BENCH.TMP in
// the card's root and deletes it again, inside one sync session, so sample
// playback stops for the run.
//
//   sysex_bench [MB] [read|write|all] [--port NAME] [--window N]
//
// NAME picks the first port whose name contains it (default "MD-7"), such as
// "Power In" or "MD-7 MIDI + HID" when both are there. Lists them if none does.

import CoreMIDI
import CryptoKit
import Foundation

var args = Array(CommandLine.arguments.dropFirst())
var portName = "MD-7"
if let i = args.firstIndex(of: "--port") {
    guard i + 1 < args.count else { print("--port needs a name"); exit(1) }
    portName = args[i + 1]
    args.removeSubrange(i...(i + 1))
}

var windows = [1, 2, 4]
if let i = args.firstIndex(of: "--window") {
    guard i + 1 < args.count, let w = Int(args[i + 1]), (1...8).contains(w) else {
        print("--window needs 1 to 8"); exit(1)
    }
    windows = [w]
    args.removeSubrange(i...(i + 1))
}

// MARK: - Encodings (doc/sysex_implementation.md §3)

func pack(_ data: [UInt8]) -> [UInt8] {
    var out: [UInt8] = []
    var i = 0
    while i < data.count {
        let group = Array(data[i..<min(i + 7, data.count)])
        var head: UInt8 = 0
        for (j, b) in group.enumerated() { head |= (b >> 7) << UInt8(j) }
        out.append(head)
        out += group.map { $0 & 0x7F }
        i += 7
    }
    return out
}

func unpack(_ data: ArraySlice<UInt8>) -> [UInt8] {
    var out: [UInt8] = []
    var i = data.startIndex
    while i < data.endIndex {
        let head = data[i]
        let end = min(i + 8, data.endIndex)
        for (j, b) in data[(i + 1)..<end].enumerated() { out.append(b | (((head >> UInt8(j)) & 1) << 7)) }
        i += 8
    }
    return out
}

let crcTable: [UInt32] = (0..<256).map { n -> UInt32 in
    var c = UInt32(n)
    for _ in 0..<8 { c = (c & 1) != 0 ? 0xEDB8_8320 ^ (c >> 1) : c >> 1 }
    return c
}

func crc32(_ data: [UInt8]) -> UInt32 {
    var c: UInt32 = 0xFFFF_FFFF
    for b in data { c = crcTable[Int((c ^ UInt32(b)) & 0xFF)] ^ (c >> 8) }
    return ~c
}

func u14(_ v: Int) -> [UInt8] { [UInt8(v & 0x7F), UInt8((v >> 7) & 0x7F)] }
func u35(_ v: UInt32) -> [UInt8] { (0..<5).map { UInt8((UInt64(v) >> (7 * UInt64($0))) & 0x7F) } }
func readU35(_ b: ArraySlice<UInt8>) -> UInt32 {
    var v: UInt64 = 0
    for (i, x) in b.prefix(5).enumerated() { v |= UInt64(x) << (7 * UInt64(i)) }
    return UInt32(truncatingIfNeeded: v)
}

func message(seq: UInt8, cmd: UInt8, _ payload: [UInt8]) -> [UInt8] {
    [0xF0, 0x7D, 0x4D, 0x37, 0x01, seq, cmd] + payload + [0xF7]
}

// MARK: - CoreMIDI

/// Milliseconds on the clock CoreMIDI stamps packets with. Replies are timed by
/// their stamp: a busy Mac can wake this program 100 ms after they arrived.
let timebase: Double = {
    var t = mach_timebase_info_data_t()
    mach_timebase_info(&t)
    return Double(t.numer) / Double(t.denom) / 1e6
}()
func clockMs(_ t: UInt64) -> Double { Double(t) * timebase }

final class Link {
    var client = MIDIClientRef()
    var inPort = MIDIPortRef()
    var outPort = MIDIPortRef()
    var dest = MIDIEndpointRef()
    let lock = NSCondition()
    var partial: [UInt8] = []
    var replies: [[UInt8]] = []

    init?() {
        func name(_ e: MIDIEndpointRef) -> String {
            var s: Unmanaged<CFString>?
            MIDIObjectGetStringProperty(e, kMIDIPropertyDisplayName, &s)
            return (s?.takeRetainedValue() as String?) ?? ""
        }
        let dests = (0..<MIDIGetNumberOfDestinations()).map { MIDIGetDestination($0) }
        let srcs = (0..<MIDIGetNumberOfSources()).map { MIDIGetSource($0) }
        guard let d = dests.first(where: { name($0).contains(portName) }),
              let s = srcs.first(where: { name($0).contains(portName) }) else {
            print("No port called \"\(portName)\". Ports: \(dests.map(name))")
            return nil
        }
        print("Using \(name(d))")
        dest = d
        MIDIClientCreateWithBlock("sysex_bench" as CFString, &client, nil)
        MIDIOutputPortCreate(client, "out" as CFString, &outPort)
        MIDIInputPortCreateWithBlock(client, "in" as CFString, &inPort) { [weak self] list, _ in
            self?.receive(list)
        }
        MIDIPortConnectSource(inPort, s, nil)
    }

    private func receive(_ list: UnsafePointer<MIDIPacketList>) {
        lock.lock()
        for packet in list.unsafeSequence() {
            let bytes = withUnsafeBytes(of: packet.pointee.data) { Array($0.prefix(Int(packet.pointee.length))) }
            for b in bytes {
                if b == 0xF0 { partial = [b] } else if !partial.isEmpty {
                    if b >= 0x80 && b != 0xF7 { if b < 0xF8 { partial = [] }; continue }
                    partial.append(b)
                    // Notices (seq 0) are not replies.
                    if b == 0xF7 { if partial.count > 5 && partial[5] != 0 {
                            replies.append(partial)
                            arrived = clockMs(packet.pointee.timeStamp)
                        }; partial = [] }
                }
            }
        }
        lock.signal()
        lock.unlock()
    }

    /// When the newest reply reached the Mac.
    private(set) var arrived = 0.0

    func send(_ bytes: [UInt8]) {
        let size = 1024 + bytes.count
        let raw = UnsafeMutableRawPointer.allocate(byteCount: size, alignment: 8)
        defer { raw.deallocate() }
        let list = raw.bindMemory(to: MIDIPacketList.self, capacity: 1)
        var p = MIDIPacketListInit(list)
        p = MIDIPacketListAdd(list, size, p, 0, bytes.count, bytes)
        MIDISend(outPort, dest, list)
    }

    /// Waits briefly, then drops any replies still queued.
    func drain() {
        Thread.sleep(forTimeInterval: 0.3)
        lock.lock(); replies.removeAll(); partial.removeAll(); lock.unlock()
    }

    func next(timeout: TimeInterval = 2) -> [UInt8]? {
        lock.lock()
        defer { lock.unlock() }
        let deadline = Date().addingTimeInterval(timeout)
        while replies.isEmpty { if !lock.wait(until: deadline) { return nil } }
        return replies.removeFirst()
    }
}

// MARK: - Runs

guard let link = Link() else { exit(1) }
var seq: UInt8 = 0
func nextSeq() -> UInt8 { seq = seq % 127 + 1; return seq }

func request(_ cmd: UInt8, _ payload: [UInt8]) -> [UInt8]? {
    let s = nextSeq()
    link.send(message(seq: s, cmd: cmd, payload))
    guard let r = link.next(), r.count >= 9, r[5] == s else { return nil }
    return r
}

guard let hello = request(0x01, [0x01] + u14(512)) else { print("No HELLO reply"); exit(1) }
print("HELLO reply: \(hello.map { String(format: "%02X", $0) }.joined(separator: " "))")
print("  Board C firmware \(hello[9]).\(hello[10]).\(hello[11]), max message \(Int(hello[20]) | Int(hello[21]) << 7), max chunk \(Int(hello[22]) | Int(hello[23]) << 7)")

var times: [Double] = []
for _ in 0..<1000 {
    let t = clockMs(mach_absolute_time())
    guard request(0x02, []) != nil else { print("PING lost"); exit(1) }
    times.append(link.arrived - t)
}
times.sort()
print(String(format: "PING round trip: median %.2f ms, 95th %.2f ms, max %.2f ms",
             times[500], times[950], times[999]))

// PARAM_GET, page 0 id 1 (modulation): Board A answers, so both hops count.
let params = (0..<100).filter { _ in request(0x10, [0x00, 0x01]).map { $0[7] == 0 } ?? false }.count
print("Parameter reads: \(params) of 100")

let chunk = 384
let megabytes = Double(args.first ?? "") ?? 0.5
let total = Int(megabytes * 1_048_576) / chunk * chunk

/// Runs `count` requests with up to `window` in flight. `make(i)` builds request i's
/// payload; `check(i, reply)` validates its reply. After a lost or refused request it
/// starts again from there, as a real transfer would, and counts both.
func run(_ label: String, cmd: UInt8, window: Int, make: (Int) -> [UInt8],
         check: (Int, [UInt8]) -> Bool) {
    link.drain()
    let count = total / chunk
    var sent = 0, done = 0, lost = 0, refused = 0
    var statuses: [UInt8: Int] = [:]
    var seqs: [UInt8] = []
    let start = Date()
    while done < count {
        while sent < count && sent - done < window {
            let s = nextSeq()
            seqs.append(s)
            link.send(message(seq: s, cmd: cmd, make(sent)))
            sent += 1
        }
        let r = link.next(timeout: 1)
        if let r = r, r.count >= 9, r[5] == seqs[done], r[7] == 0, check(done, r) {
            done += 1
            continue
        }
        if let r = r, r.count > 7, r[5] == seqs[done] {
            if r[7] == 0x0D {
                print("\(label): cancelled on the device after \(done) chunks")
                exit(2)
            }
            statuses[r[7], default: 0] += 1
            refused += 1
        } else {
            lost += 1
            print(String(format: "  no answer to chunk %d, %.1f s in", done, Date().timeIntervalSince(start)))
        }
        if lost + refused > 50 { print("\(label): gave up at chunk \(done)"); return }
        link.drain()
        seqs.removeSubrange(done...)
        sent = done
    }
    let secs = Date().timeIntervalSince(start)
    let errors = lost + refused == 0 ? "no errors" : "\(lost) lost, \(refused) refused \(statuses), all resent"
    print(String(format: "%@: %d KB in %.2f s = %.1f KB/s, %@", label, total / 1024, secs,
                 Double(total) / 1024 / secs, errors))
}

let file = Array("BENCH.TMP".utf8) + [0]
let fileData = (0..<total).map { UInt8(truncatingIfNeeded: $0 &* 31 &+ $0 >> 8) }
let fileHash = [UInt8](SHA256.hash(data: fileData))

func part(_ i: Int) -> [UInt8] { Array(fileData[(i * chunk)..<((i + 1) * chunk)]) }
func readPayload(_ i: Int) -> [UInt8] { file + u35(UInt32(i * chunk)) + u14(chunk) }
func readCheck(_ i: Int, _ r: [UInt8]) -> Bool {
    let n = Int(r[13]) | Int(r[14]) << 7
    let data = unpack(r[15..<(15 + n + (n + 6) / 7)])
    let crc = readU35(r[(15 + n + (n + 6) / 7)...])
    return data == part(i) && crc == crc32(data)
}
let chunkPayloads = (0..<(total / chunk)).map { i -> [UInt8] in
    let data = part(i)
    return u35(UInt32(i * chunk)) + u14(chunk) + pack(data) + u35(crc32(data))
}

/// A request that must succeed for the run to mean anything.
func must(_ label: String, _ cmd: UInt8, _ payload: [UInt8]) {
    let r = request(cmd, payload)
    guard let r = r, r[7] == 0 else {
        if let r = r, r[7] == 0x0D { print("\(label): cancelled on the device"); exit(2) }
        print("\(label) failed")
        _ = request(0x2B, [])
        exit(1)
    }
}

/// Writes the file, timing the chunks under `label` (nil: not timed).
func write(_ label: String?, window: Int) {
    must("WRITE_BEGIN", 0x24, file + u35(UInt32(total)) + pack(fileHash))
    if let label = label {
        run(label, cmd: 0x25, window: window, make: { chunkPayloads[$0] }) { _, _ in true }
    } else {
        for payload in chunkPayloads { must("WRITE_CHUNK", 0x25, payload) }
    }
    must("WRITE_END", 0x26, [])
}

print("Moving \(total / 1024) KB per run, \(chunk)-byte chunks")
let only = args.count > 1 ? args[1] : "all"
must("SYNC_BEGIN", 0x2A, [])
if only == "read" { write(nil, window: 1) }
for window in windows {
    if only == "all" || only == "write" {
        write("Host → device SD, window \(window)", window: window)
    }
    if only == "all" || only == "read" {
        run("Device → host, window \(window)", cmd: 0x23, window: window, make: readPayload, check: readCheck)
    }
}
link.drain()
must("DELETE", 0x28, file)
must("SYNC_END", 0x2B, [])
