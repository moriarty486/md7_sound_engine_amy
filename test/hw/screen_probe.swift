// screen_probe.swift — tries the MD-7 screen mirror (doc/sysex_implementation.md §7) over USB MIDI.
//
// macOS only (CoreMIDI). Build and run with the MD-7 connected, USB MIDI on:
//   swiftc -O test/hw/screen_probe.swift -o /tmp/screen_probe && /tmp/screen_probe [seconds] [out.ppm]
//   QUIET=8 /tmp/screen_probe checks that Board C stops the stream when the host goes quiet.
//   NOSUB=1 /tmp/screen_probe … runs the timing loop without subscribing, as a control.
//
// 1. Times PARAM_GET round trips (host → C → A → C → host) with the mirror off.
// 2. Subscribes to state and tiles for `seconds` (default 20), keeps timing PARAM_GET meanwhile,
//    decodes every tile into a 428 × 142 picture, and checks frame numbers and CRCs. A skipped
//    frame or bad CRC subscribes again, as an editor would.
// 3. Unsubscribes, times PARAM_GET again, and writes the last picture as a PPM.

import CoreMIDI
import Foundation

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
func rdU14(_ b: [UInt8], _ i: Int) -> Int { Int(b[i]) | Int(b[i + 1]) << 7 }
func rdU35(_ b: [UInt8], _ i: Int) -> UInt32 {
    var v: UInt64 = 0
    for k in 0..<5 { v |= UInt64(b[i + k]) << (7 * UInt64(k)) }
    return UInt32(truncatingIfNeeded: v)
}

func message(seq: UInt8, cmd: UInt8, _ payload: [UInt8]) -> [UInt8] {
    [0xF0, 0x7D, 0x4D, 0x37, 0x01, seq, cmd] + payload + [0xF7]
}

final class Link {
    var client = MIDIClientRef()
    var inPort = MIDIPortRef()
    var outPort = MIDIPortRef()
    var dest = MIDIEndpointRef()
    let lock = NSCondition()
    var partial: [UInt8] = []
    var replies: [[UInt8]] = []
    var notices: [(Date, [UInt8])] = []
    var noticeBytes = 0

    init?() {
        func name(_ e: MIDIEndpointRef) -> String {
            var s: Unmanaged<CFString>?
            MIDIObjectGetStringProperty(e, kMIDIPropertyDisplayName, &s)
            return (s?.takeRetainedValue() as String?) ?? ""
        }
        let dests = (0..<MIDIGetNumberOfDestinations()).map { MIDIGetDestination($0) }
        let srcs = (0..<MIDIGetNumberOfSources()).map { MIDIGetSource($0) }
        guard let d = dests.first(where: { name($0).contains("MD-7") }),
              let s = srcs.first(where: { name($0).contains("MD-7") }) else {
            print("No MD-7 MIDI port. Ports: \(dests.map(name))")
            return nil
        }
        dest = d
        MIDIClientCreateWithBlock("screen_probe" as CFString, &client, nil)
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
                    if b == 0xF7 {
                        if partial.count > 7 && partial[1] == 0x7D && partial[2] == 0x4D && partial[3] == 0x37 {
                            if partial[5] != 0 { replies.append(partial) } else {
                                notices.append((Date(), partial)); noticeBytes += partial.count
                            }
                        }
                        partial = []
                    }
                }
            }
        }
        lock.signal()
        lock.unlock()
    }

    func send(_ bytes: [UInt8]) {
        let size = 1024 + bytes.count
        let raw = UnsafeMutableRawPointer.allocate(byteCount: size, alignment: 8)
        defer { raw.deallocate() }
        let list = raw.bindMemory(to: MIDIPacketList.self, capacity: 1)
        var p = MIDIPacketListInit(list)
        p = MIDIPacketListAdd(list, size, p, 0, bytes.count, bytes)
        MIDISend(outPort, dest, list)
    }

    func next(timeout: TimeInterval = 2) -> [UInt8]? {
        lock.lock()
        defer { lock.unlock() }
        let deadline = Date().addingTimeInterval(timeout)
        while replies.isEmpty { if !lock.wait(until: deadline) { return nil } }
        return replies.removeFirst()
    }

    func takeNotices() -> [(Date, [UInt8])] {
        lock.lock(); defer { lock.unlock() }
        let n = notices; notices.removeAll(); return n
    }
}

guard let link = Link() else { exit(1) }
var seq: UInt8 = 0
func request(_ cmd: UInt8, _ payload: [UInt8], timeout: TimeInterval = 2) -> [UInt8]? {
    seq = seq % 127 + 1
    let s = seq
    link.send(message(seq: s, cmd: cmd, payload))
    while let r = link.next(timeout: timeout) { if r[5] == s { return r } }
    return nil
}
func hex(_ b: ArraySlice<UInt8>) -> String { b.map { String(format: "%02X", $0) }.joined(separator: " ") }

let seconds = Double(CommandLine.arguments.dropFirst().first ?? "") ?? 20
let outPath = CommandLine.arguments.count > 2 ? CommandLine.arguments[2] : "/tmp/md7_screen.ppm"

guard let hello = request(0x01, [0x01] + u14(512)) else { print("No HELLO reply"); exit(1) }
print("HELLO: \(hex(hello[7...]))")

func timeParams(_ label: String, count: Int) {
    var t: [Double] = []
    var lost = 0
    for _ in 0..<count {
        let s = Date()
        if request(0x10, [0x00, 0x01], timeout: 1) != nil { t.append(Date().timeIntervalSince(s) * 1000) } else { lost += 1 }
        Thread.sleep(forTimeInterval: 0.02)
    }
    t.sort()
    guard !t.isEmpty else { print("\(label): no PARAM_GET replies"); return }
    let mean = t.reduce(0, +) / Double(t.count)
    print(String(format: "%@: PARAM_GET round trip mean %.2f ms, median %.2f, 95th %.2f, max %.2f (%d lost)",
                 label, mean, t[t.count / 2], t[t.count * 95 / 100], t.last!, lost))
}

timeParams("Mirror off", count: 100)

// Picture and stream bookkeeping.
let W = 428, H = 142
var fb = [UInt16](repeating: 0, count: W * H)
var covered = [Bool](repeating: false, count: W * H)
var lastFrame = -1, tiles = 0, gaps = 0, badCrc = 0, badDecode = 0, resubs = 0, states = 0
var tileBytes = 0, firstTile: Date?, fullAt: Date?, lastState = ""
var start = Date()

func decode2(_ d: [UInt8], w: Int, h: Int) -> [UInt16]? {
    guard d.count >= 1 else { return nil }
    let n = Int(d[0])
    guard n >= 1 && n <= 16 && d.count >= 1 + 2 * n else { return nil }
    let pal = (0..<n).map { UInt16(d[1 + 2 * $0]) | UInt16(d[2 + 2 * $0]) << 8 }
    var px = [UInt16](repeating: 0, count: w * h)
    var at = 0, i = 1 + 2 * n
    func put(_ c: UInt16) -> Bool { guard at < w * h else { return false }; px[at] = c; at += 1; return true }
    func above() -> Bool { guard at >= w && at < w * h else { return false }; px[at] = px[at - w]; at += 1; return true }
    while at < w * h {
        guard i < d.count else { return nil }
        let b = Int(d[i]); i += 1
        let lo = b & 15
        if b < 0xC0 {
            guard lo < n else { return nil }
            for _ in 0...(b >> 4) { if !put(pal[lo]) { return nil } }
        } else if b < 0xD0 {
            guard lo < n, i < d.count else { return nil }
            let r = 13 + Int(d[i]); i += 1
            for _ in 0..<r { if !put(pal[lo]) { return nil } }
        } else if b < 0xE0 {
            for _ in 0...lo { if !above() { return nil } }
        } else if b < 0xF0 {
            guard i < d.count else { return nil }
            let r = 17 + (lo << 8 | Int(d[i])); i += 1
            for _ in 0..<r { if !above() { return nil } }
        } else {
            let k = lo + 2
            for j in 0..<k {
                guard i + j / 2 < d.count else { return nil }
                let byte = d[i + j / 2]
                let c = Int(j % 2 == 0 ? byte >> 4 : byte & 15)
                guard c < n, put(pal[c]) else { return nil }
            }
            i += (k + 1) / 2
        }
    }
    return i == d.count ? px : nil
}

func subscribe(_ flags: UInt8) -> Bool {
    guard let r = request(0x18, [flags], timeout: 1) else { print("SUBSCRIBE \(flags): no reply"); return false }
    if r[7] != 0 { print("SUBSCRIBE \(flags): status \(String(format: "%02X", r[7]))") }
    return r[7] == 0
}

func handle(_ at: Date, _ m: [UInt8]) {
    let cmd = m[6]
    let p = Array(m[7..<(m.count - 1)])
    if cmd == 0x71 {
        guard p.count >= 5 else { print("short state"); return }
        let len = rdU14(p, 3)
        let text = String(decoding: unpack(p[5...]).prefix(len), as: UTF8.self)
        states += 1
        let line = "mode \(p[0]) page \(p[1]) row \(p[2] == 0x7F ? "none" : String(p[2])): " +
            text.replacingOccurrences(of: "\n", with: " | ")
        if line != lastState { print(String(format: "  [%6.2f s] state %@", at.timeIntervalSince(start), line)); lastState = line }
    } else if cmd == 0x72 {
        guard p.count >= 18 else { badDecode += 1; return }
        let frame = rdU14(p, 0), x = rdU14(p, 2), y = rdU14(p, 4), w = rdU14(p, 6), h = rdU14(p, 8)
        let fmt = p[10], n = rdU14(p, 11)
        let packed = n + (n + 6) / 7
        guard p.count == 13 + packed + 5 else { badDecode += 1; return }
        let data = Array(unpack(p[13..<(13 + packed)]).prefix(n))
        tiles += 1; tileBytes += m.count
        if firstTile == nil { firstTile = at }
        let skipped = lastFrame >= 0 && frame != (lastFrame + 1) & 0x3FFF
        lastFrame = frame
        if crc32(data) != rdU35(p, 13 + packed) { badCrc += 1; resubs += 1; _ = subscribe(3); return }
        if skipped { gaps += 1; resubs += 1; _ = subscribe(3) }
        guard fmt == 2, x + w <= W, y + h <= H, let px = decode2(data, w: w, h: h) else { badDecode += 1; return }
        for r in 0..<h { for c in 0..<w { fb[(y + r) * W + x + c] = px[r * w + c]; covered[(y + r) * W + x + c] = true } }
        if fullAt == nil && !covered.contains(false) { fullAt = at }
    }
}

// QUIET=n subscribes, then says nothing for n seconds: Board C should stop the stream after 3 s.
if let q = ProcessInfo.processInfo.environment["QUIET"], let secs = Double(q) {
    start = Date()
    guard subscribe(3) else { exit(1) }
    Thread.sleep(forTimeInterval: secs)
    let got = link.takeNotices()
    let last = got.last.map { $0.0.timeIntervalSince(start) } ?? 0
    print(String(format: "Quiet host: %d notices, the last %.2f s after subscribing (stream should stop near 3 s)",
                 got.count, last))
    exit(0)
}

// NOSUB=1 runs the same loop without subscribing, as a control.
let noSub = ProcessInfo.processInfo.environment["NOSUB"] != nil
start = Date()
if !noSub { guard subscribe(3) else { exit(1) } }
var during: [Double] = []
var lostDuring = 0
var lastPing = Date()
while Date().timeIntervalSince(start) < seconds {
    let s = Date()
    if request(0x10, [0x00, 0x01], timeout: 1) != nil { during.append(Date().timeIntervalSince(s) * 1000) } else { lostDuring += 1 }
    for (t, m) in link.takeNotices() { handle(t, m) }
    if Date().timeIntervalSince(lastPing) > 1 { _ = request(0x02, []); lastPing = Date() }
    Thread.sleep(forTimeInterval: 0.02)
}
let elapsed = Date().timeIntervalSince(start)
for (t, m) in link.takeNotices() { handle(t, m) }
if !noSub { _ = subscribe(0) }

during.sort()
if !during.isEmpty {
    let mean = during.reduce(0, +) / Double(during.count)
    print(String(format: "%@: PARAM_GET round trip mean %.2f ms, median %.2f, 95th %.2f, max %.2f (%d lost)",
                 noSub ? "Loop, no mirror" : "Mirror on ", mean, during[during.count / 2], during[during.count * 95 / 100], during.last!, lostDuring))
}
print(String(format: "Stream: %d tiles, %d bytes of tile SysEx in %.1f s (%.0f B/s), %d states",
             tiles, tileBytes, elapsed, Double(tileBytes) / elapsed, states))
print("  frame gaps \(gaps), bad CRC \(badCrc), undecodable \(badDecode), resubscribes \(resubs)")
if let f = firstTile { print(String(format: "  first tile %.0f ms after subscribing", f.timeIntervalSince(start) * 1000)) }
if let f = fullAt { print(String(format: "  whole screen covered %.0f ms after subscribing", f.timeIntervalSince(start) * 1000)) } else {
    print("  whole screen never covered (\(covered.filter { $0 }.count) of \(W * H) pixels)")
}

Thread.sleep(forTimeInterval: 0.5)
let after = link.takeNotices()
print("Notices after unsubscribing: \(after.count)")
timeParams("After      ", count: 50)

var ppm = Array("P6\n\(W) \(H)\n255\n".utf8)
for v in fb {
    // RGB565, little-endian on the wire.
    let r = UInt8((v >> 11) & 31), g = UInt8((v >> 5) & 63), b = UInt8(v & 31)
    ppm += [r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2]
}
FileManager.default.createFile(atPath: outPath, contents: Data(ppm))
print("Picture: \(outPath)")
