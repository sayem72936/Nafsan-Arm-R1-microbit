// ============================================================================
//  NAFSAN micro:bit robots - shared core (same in every robot)
//  * DFRobot micro:Driver (DFR0548) driver: PCA9685 PWM chip at I2C 0x40
//      servo S1..S8  -> PCA9685 channel 15..8      (50 Hz, pulse in microseconds)
//      motor M1..M4  -> channels (7,6) (5,4) (3,2) (1,0) into the HR8833 drivers
//  * Bluetooth LE UART: the phone app sends text commands ending in a newline
//  * HC-SR04P ultrasonic sensor (3.3 V version) on the P1 / P2 headers
//  No extensions needed except "bluetooth" (already in pxt.json).
// ============================================================================

namespace drv {
    const ADDR = 0x40
    let ready = false

    function w8(reg: number, v: number) {
        const b = pins.createBuffer(2)
        b[0] = reg
        b[1] = v
        pins.i2cWriteBuffer(ADDR, b)
    }

    function r8(reg: number): number {
        pins.i2cWriteNumber(ADDR, reg, NumberFormat.UInt8BE, true)
        return pins.i2cReadNumber(ADDR, NumberFormat.UInt8BE)
    }

    /** Wake the PCA9685, 50 Hz, auto-increment on. */
    export function init() {
        w8(0x00, 0x00)
        const old = r8(0x00)
        w8(0x00, (old & 0x7F) | 0x10)          // sleep
        w8(0xFE, 121)                          // prescale: 25 MHz / 4096 / 50 Hz - 1
        w8(0x00, old)
        control.waitMicros(5000)
        w8(0x00, old | 0xA1)                   // restart + auto-increment + all-call
        ready = true
    }

    /** One PWM channel: on at 0, off at `off` (0..4095). */
    export function pwm(ch: number, off: number) {
        if (!ready) init()
        off = Math.max(0, Math.min(4095, Math.round(off)))
        const b = pins.createBuffer(5)
        b[0] = 0x06 + 4 * ch
        b[1] = 0
        b[2] = 0
        b[3] = off & 0xFF
        b[4] = (off >> 8) & 0x0F
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo S1..S8, pulse in microseconds (0 = signal off, the servo goes limp). */
    export function servoUs(s: number, us: number) {
        pwm(16 - s, us <= 0 ? 0 : us * 4096 / 20000)
    }

    /** All 8 servo headers in one I2C write. us[0] = S1 ... us[7] = S8. */
    export function servosUs(us: number[]) {
        if (!ready) init()
        const b = pins.createBuffer(33)
        b[0] = 0x06 + 4 * 8                    // channel 8 = S8 first
        for (let ch = 8; ch < 16; ch++) {
            const s = 16 - ch
            const v = s <= us.length && us[s - 1] > 0 ? Math.round(us[s - 1] * 4096 / 20000) : 0
            const i = 1 + 4 * (ch - 8)
            b[i] = 0
            b[i + 1] = 0
            b[i + 2] = v & 0xFF
            b[i + 3] = (v >> 8) & 0x0F
        }
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo angle 0..180 deg -> pulse 544..2400 us (the same scale as the Arduino Servo library,
     *  so every angle tested in the CAD fit checks means the same thing here). */
    export function angleUs(deg: number): number {
        deg = Math.max(0, Math.min(180, deg))
        return 544 + deg * 1856 / 180
    }

    /** DC motor M1..M4, speed -255..255 (+ = "forward" as wired: motor red wire on +). */
    export function motor(m: number, speed: number) {
        speed = Math.max(-255, Math.min(255, speed))
        const pp = (4 - m) * 2 + 1
        const pn = (4 - m) * 2
        const v = Math.abs(speed) * 16
        if (speed >= 0) {
            pwm(pn, 0)
            pwm(pp, v)
        } else {
            pwm(pp, 0)
            pwm(pn, v)
        }
    }

    export function motorsOff() {
        for (let m = 1; m <= 4; m++) motor(m, 0)
    }
}

namespace sonar {
    let trig = DigitalPin.P1
    let echo = DigitalPin.P2

    export function setPins(t: DigitalPin, e: DigitalPin) {
        trig = t
        echo = e
    }

    /** Distance in cm (400 = nothing in range). */
    export function cm(): number {
        pins.setPull(echo, PinPullMode.PullDown)
        pins.digitalWritePin(trig, 0)
        control.waitMicros(2)
        pins.digitalWritePin(trig, 1)
        control.waitMicros(10)
        pins.digitalWritePin(trig, 0)
        const us = pins.pulseIn(echo, PulseValue.High, 23000)
        if (us <= 0) return 400
        return Math.min(400, Math.idiv(us, 58))
    }
}

namespace link {
    export let connected = false
    export let lastCmd = 0
    let handler: (c: string) => void = null

    /** Start the Bluetooth UART; every character received is passed to `h`. */
    export function start(h: (c: string) => void) {
        handler = h
        bluetooth.startUartService()
        bluetooth.onBluetoothConnected(function () {
            connected = true
            lastCmd = control.millis()
        })
        bluetooth.onBluetoothDisconnected(function () {
            connected = false
            if (handler) handler("D")          // link lost: stop everything
        })
        bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
            const s = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine))
            lastCmd = control.millis()
            for (let i = 0; i < s.length; i++) {
                const c = s.charAt(i)
                if (c != "\r" && c != " " && handler) handler(c)
            }
        })
    }

    export function send(s: string) {
        if (connected) bluetooth.uartWriteString(s + "\n")
    }
}

function clamp(v: number, lo: number, hi: number): number {
    return v < lo ? lo : (v > hi ? hi : v)
}

/** 0..1 eased (cosine) */
function smooth(s: number): number {
    return 0.5 - 0.5 * Math.cos(Math.PI * s)
}

/** Short tone on the micro:bit V2 speaker, without stopping the program. */
function beep(ms: number, hz: number) {
    control.inBackground(function () {
        music.playTone(hz, ms)
    })
}

// ============================================================================
//  NAFSAN ARM R1 - micro:bit edition: 3D-printed desktop robot arm (4 axes + gripper)
// ============================================================================
//  Hardware : BBC micro:bit V2 in a DFRobot micro:Driver (DFR0548), 5 micro servos
//             S1 base, S2 shoulder, S3 elbow, S4 wrist (MG90S), S5 gripper (SG90 or MG90S),
//             2 x 18650 + 5 V buck into the micro:Driver power terminal.
//  Phone app: PhoneApp/NafsanArm_Controller.html (Web Bluetooth, Bluetooth UART, no pairing).
//
//  Joint values (what the app shows):
//    base     0..180   90 = forward, more = turn left
//    shoulder 0..180   elevation of the upper arm (0 = reaching forward, 90 = straight up)
//    elbow    0..180   90 = forearm at right angles to the upper arm, 180 = straight
//    wrist    0..180   90 = hand in line with the forearm, more = hand tips up
//    gripper  0..100   % open (0 = jaws touching)
//
//  Bluetooth commands (text, each line ends with a newline):
//    b### s### e### w###   move a joint to ### (e.g. "b120")
//    g###                  gripper 0..100 % open
//    v#                    speed 1..9
//    H home   O open gripper   C close gripper   R record this pose   P play recorded poses (loops)
//    X stop (freeze)   Z clear the recorded poses   D demo (pick and place)   T joint test
//    K calibrate: every servo to its middle (90 deg) - for fitting the horns
//  If the phone disconnects, the arm freezes where it is.
//  The arm answers every 300 ms:  T,base,shoulder,elbow,wrist,gripper,poses,mode
//
//  micro:bit buttons: A = home, B = demo on / off, A+B = record this pose.
//  Every move is checked by poseSafe() first: a pose that would hit the table, the base box or the
//  arm itself is refused with a low beep. The numbers below are read by CAD/firmware_sim.py and
//  CAD/check_fit.py, which test them against the real 3D parts.
// ============================================================================

// ---------------- calibration (see the build guide, section 8) ----------------
const TRIM = [0, 0, 0, 0, 0]            // degrees, if a link is a little off at 90
// +1 or -1: which way each servo turns. Run the joint test (T): every joint must move the way
// the guide says. If one goes the wrong way, flip its sign here.
const DIR = [1, 1, -1, 1, 1]

// ---------------- arm geometry (mm) - the same numbers as CAD/arm_generator.py ----------------
const L1 = 75.0             // shoulder axis -> elbow axis
const L2 = 75.0             // elbow axis -> wrist axis
const Z_SH = 95.0           // shoulder axis above the table
const YAW_X = 22.0          // base axis: this far in front of the middle of the base box
const U5 = 26.0             // gripper servo / jaw pivots in the hand
const V5 = 9.0
const GRIP_MAX = 35.0       // each jaw turns this far from closed (0 %) to open (100 %)
const BOX_X0 = -72.0        // base box (seen from above)
const BOX_X1 = 68.0
const BOX_Y = 55.0
const BOX_TOP = 56.0        // top of the lid + the power switch + the micro:bit
const TT_R = 45.0           // turntable
const TT_TOP = 63.4
const CLEAR = 2.0           // keep at least this much air between parts

// ---------------- joints ----------------
const J_MIN = [0, 5, 30, 5, 0]
const J_MAX = [180, 175, 178, 175, 100]
const HOME = [90, 90, 90, 90, 50]
const TICK_MS = 20          // 50 Hz
const TELE_MS = 300

// ---------------- built-in demo: pick up the cube on the right, put it down on the left ----------------
// base, shoulder, elbow, wrist, gripper %, pause after the move (ms)
const DEMO = [
    [90, 90, 90, 90, 50, 300],     // home
    [74, 38, 117, 25, 100, 200],   // above the cube
    [74, 24, 118, 39, 100, 200],   // down, jaws open
    [74, 24, 118, 39, 40, 400],    // grip
    [74, 38, 117, 25, 40, 100],    // lift
    [122, 36, 120, 24, 40, 100],   // swing to the left
    [122, 22, 121, 37, 40, 200],   // down
    [122, 22, 121, 37, 100, 300],  // let go
    [122, 36, 120, 24, 100, 100],  // up
    [90, 90, 90, 90, 50, 600],     // home
]

// ---------------- safety shapes (see poseSafe) ----------------
// Every moving part is wrapped in one or two capsules (round-ended bars) drawn in the arm's own plane:
// r = distance from the base axis along the arm, z = height. lat / latW = where the capsule sits sideways
// and its half width. Each capsule belongs to a link (0 upper arm, 1 forearm, 2 hand, 3 jaw A, 4 jaw B)
// and is given in that link's frame: u = along the link from its joint, n = across it.
// CAD/guard_shapes.py measures the 3D parts and writes this table.
// --- guard shapes (CAD/guard_shapes.py) ---
// link, u0, n0, u1, n1, radius, lat, half width
const CAPS = [
    [0, 0.0, 0.00, 45.0, 0.00, 13.2, 2.5, 5.4],   // upper arm
    [0, 57.0, 0.00, 80.0, 0.00, 13.3, 0.9, 14.5],   // upper arm
    [1, 0.0, 0.00, 45.0, 0.00, 13.2, 17.4, 5.4],   // forearm
    [1, 57.0, 0.00, 80.0, 0.00, 13.3, 19.0, 14.5],   // forearm
    [2, 0.0, 0.00, 0.0, 0.00, 19.2, 1.1, 4.0],   // hand
    [2, 23.0, 1.50, 42.0, 1.50, 19.2, -4.8, 18.5],   // hand
    [3, 0.0, 0.00, 24.0, -4.85, 10.6, -16.2, 6.6],   // jaw A
    [3, 24.0, -5.60, 43.0, -5.60, 4.4, -16.2, 6.6],   // jaw A
    [4, 0.0, 0.00, 24.0, 4.85, 10.6, -16.2, 6.6],   // jaw B
    [4, 24.0, 5.60, 43.0, 5.60, 4.6, -16.2, 6.6],   // jaw B
]
const TOWER_R = 20.3        // tower + shoulder servo
const TOWER_TOP = 112.8
const TOWER_LAT0 = 10.2     // ... sideways
const TOWER_LAT1 = 37.0
// --- end guard shapes ---

// ============================================================================ state
const DEG = Math.PI / 180
const NCAP = CAPS.length
let cR0: number[] = []
let cZ0: number[] = []
let cR1: number[] = []
let cZ1: number[] = []
for (let k = 0; k < NCAP; k++) {
    cR0.push(0)
    cZ0.push(0)
    cR1.push(0)
    cZ1.push(0)
}
let la = [0, 0, 0, 0, 0]
let ox = [0, 0, 0, 0, 0]
let oz = [0, 0, 0, 0, 0]
let ca = [0, 0, 0, 0, 0]
let sa = [0, 0, 0, 0, 0]

let cur = [90, 90, 90, 90, 50]          // where each joint is now
let tgt = [90, 90, 90, 90, 50]          // ... is heading
let from = [0, 0, 0, 0, 0]              // smooth move (home, play, demo)
let to = [0, 0, 0, 0, 0]
let moveT = 0
let moveN = 0
let speedLvl = 5
const MANUAL = "M"
const PLAY = "P"
const DEMOING = "D"
const TESTING = "T"
let mode = MANUAL
let seqIdx = 0
let pauseMs = 0
let holdTill = 0
const MAX_POSES = 30
let poses: number[] = []                // recorded poses, 5 numbers each (kept until power-off)
let testJ = 0
let testPhase = 0

// ============================================================================ helpers
function vmax(): number { return 0.4 + 0.3 * speedLvl }          // degrees per tick (speed 5 = 95 deg/s)
function ease(s: number): number { return s * s * (3 - 2 * s) }
function beepOk() { beep(60, 2200) }
function beepErr() { beep(120, 400) }

function servoPulse(i: number, q: number): number {
    let deg = 0
    if (i == 4) deg = 90 + DIR[4] * (q / 100 * GRIP_MAX - GRIP_MAX / 2)
    else deg = 90 + DIR[i] * (q - 90)
    return drv.angleUs(deg + TRIM[i])
}

function writeServos() {
    let us: number[] = []
    for (let i = 0; i < 5; i++) us.push(servoPulse(i, cur[i]))
    drv.servosUs(us)
}

// ---------------- safety: no part of the arm may hit the table, the base box or itself ----------------
function segBox(ax: number, ay: number, bx: number, by: number, x0: number, x1: number, y0: number, y1: number): boolean {
    let t0 = 0                                     // does the segment a-b touch the box? (Liang-Barsky)
    let t1 = 1
    const p = [ax - bx, bx - ax, ay - by, by - ay]
    const d = [ax - x0, x1 - ax, ay - y0, y1 - ay]
    for (let i = 0; i < 4; i++) {
        if (p[i] == 0) {
            if (d[i] < 0) return false
            continue
        }
        const t = d[i] / p[i]
        if (p[i] < 0) {
            if (t > t1) return false
            if (t > t0) t0 = t
        } else {
            if (t < t0) return false
            if (t < t1) t1 = t
        }
    }
    return true
}

function ptSeg2(px: number, pz: number, ax: number, az: number, bx: number, bz: number): number {
    const dx = bx - ax
    const dz = bz - az
    const l2 = dx * dx + dz * dz
    const t = l2 > 0 ? clamp(((px - ax) * dx + (pz - az) * dz) / l2, 0, 1) : 0
    const ex = ax + t * dx - px
    const ez = az + t * dz - pz
    return ex * ex + ez * ez
}

function segSeg2(a: number, b: number): number {     // squared distance between two capsule centre lines
    const ux = cR1[a] - cR0[a], uz = cZ1[a] - cZ0[a], vx = cR1[b] - cR0[b], vz = cZ1[b] - cZ0[b]
    const d1 = vx * (cZ0[a] - cZ0[b]) - vz * (cR0[a] - cR0[b])
    const d2 = vx * (cZ1[a] - cZ0[b]) - vz * (cR1[a] - cR0[b])
    const d3 = ux * (cZ0[b] - cZ0[a]) - uz * (cR0[b] - cR0[a])
    const d4 = ux * (cZ1[b] - cZ0[a]) - uz * (cR1[b] - cR0[a])
    if (d1 * d2 < 0 && d3 * d4 < 0) return 0          // they cross
    let m = ptSeg2(cR0[a], cZ0[a], cR0[b], cZ0[b], cR1[b], cZ1[b])
    m = Math.min(m, ptSeg2(cR1[a], cZ1[a], cR0[b], cZ0[b], cR1[b], cZ1[b]))
    m = Math.min(m, ptSeg2(cR0[b], cZ0[b], cR0[a], cZ0[a], cR1[a], cZ1[a]))
    return Math.min(m, ptSeg2(cR1[b], cZ1[b], cR0[a], cZ0[a], cR1[a], cZ1[a]))
}

function armShapes(q: number[]) {
    la[0] = q[1] * DEG                                  // upper arm
    la[1] = (q[1] + q[2] - 180) * DEG                   // forearm
    la[2] = (q[1] + q[2] + q[3] - 270) * DEG            // hand
    const jaw = q[4] / 100 * GRIP_MAX * DEG
    la[3] = la[2] + jaw                                 // jaw A
    la[4] = la[2] - jaw                                 // jaw B
    for (let i = 0; i < 5; i++) {
        ca[i] = Math.cos(la[i])
        sa[i] = Math.sin(la[i])
    }
    ox[0] = 0
    oz[0] = Z_SH                                        // joints
    ox[1] = L1 * ca[0]
    oz[1] = Z_SH + L1 * sa[0]
    ox[2] = ox[1] + L2 * ca[1]
    oz[2] = oz[1] + L2 * sa[1]
    ox[3] = ox[2] + U5 * ca[2] - V5 * sa[2]
    oz[3] = oz[2] + U5 * sa[2] + V5 * ca[2]
    ox[4] = ox[2] + U5 * ca[2] + V5 * sa[2]
    oz[4] = oz[2] + U5 * sa[2] - V5 * ca[2]
    for (let k = 0; k < NCAP; k++) {
        const d = CAPS[k]
        const l = d[0]
        cR0[k] = ox[l] + d[1] * ca[l] - d[2] * sa[l]
        cZ0[k] = oz[l] + d[1] * sa[l] + d[2] * ca[l]
        cR1[k] = ox[l] + d[3] * ca[l] - d[4] * sa[l]
        cZ1[k] = oz[l] + d[3] * sa[l] + d[4] * ca[l]
    }
}

function poseSafe(q: number[]): boolean {
    for (let i = 0; i < 5; i++) if (q[i] < J_MIN[i] - 0.01 || q[i] > J_MAX[i] + 0.01) return false
    armShapes(q)
    const yaw = (q[0] - 90) * DEG
    const cy = Math.cos(yaw)
    const sy = Math.sin(yaw)
    for (let i = 0; i < NCAP; i++) {
        const rad = CAPS[i][5], lat = CAPS[i][6], latW = CAPS[i][7]
        const r0 = cR0[i], z0 = cZ0[i], r1 = cR1[i], z1 = cZ1[i]
        const m = rad + CLEAR
        const zlo = Math.min(z0, z1)
        if (zlo - rad < CLEAR) return false                                            // table
        if (zlo < TT_TOP + m && segBox(r0, z0, r1, z1, -TT_R - m, TT_R + m, -1, TT_TOP + m)) return false   // turntable
        if (zlo < TOWER_TOP + m && lat + latW > TOWER_LAT0 - CLEAR && lat - latW < TOWER_LAT1 + CLEAR &&
            segBox(r0, z0, r1, z1, -TOWER_R - m, TOWER_R + m, -1, TOWER_TOP + m)) return false         // tower
        const zl = BOX_TOP + m                                                          // base box: the low part,
        if (zlo < zl) {                                                                 // seen from above
            let t0 = 0
            let t1 = 1
            if (z0 > zl) t0 = (zl - z0) / (z1 - z0)
            if (z1 > zl) t1 = (zl - z0) / (z1 - z0)
            const ra = r0 + t0 * (r1 - r0), rb = r0 + t1 * (r1 - r0)
            const mb = rad + latW + CLEAR
            if (segBox(YAW_X + ra * cy - lat * sy, ra * sy + lat * cy, YAW_X + rb * cy - lat * sy, rb * sy + lat * cy,
                BOX_X0 - mb, BOX_X1 + mb, -BOX_Y - mb, BOX_Y + mb)) return false
        }
    }
    // the hand and the jaws must not fold onto the upper arm, the jaws not onto the forearm
    for (let i = 0; i < NCAP; i++) {
        const li = CAPS[i][0]
        if (li < 2) continue
        for (let j = 0; j < NCAP; j++) {
            const lj = CAPS[j][0]
            if (lj > 1 || (lj == 1 && li == 2)) continue
            if (Math.abs(CAPS[i][6] - CAPS[j][6]) >= CAPS[i][7] + CAPS[j][7] + CLEAR) continue   // side by side: they pass
            const d = CAPS[i][5] + CAPS[j][5] + CLEAR
            if (segSeg2(i, j) < d * d) return false
        }
    }
    return true
}

// ---------------- recorded poses (in RAM: lost at power-off) ----------------
function recordPose() {
    if (poses.length >= MAX_POSES * 5) {
        beepErr()
        return
    }
    for (let i = 0; i < 5; i++) poses.push(Math.round(cur[i]))
    beep(60, 2600)
}

function clearPoses() {
    poses = []
    beep(200, 1200)
}

// ---------------- motion ----------------
function stopAll() {
    mode = MANUAL
    moveN = 0
    for (let i = 0; i < 5; i++) tgt[i] = cur[i]
}

function startMove(goal: number[]) {                // smooth, all joints arrive together
    let big = 0
    for (let i = 0; i < 5; i++) {
        from[i] = cur[i]
        to[i] = clamp(goal[i], J_MIN[i], J_MAX[i])
        const d = Math.abs(to[i] - from[i]) * (i == 4 ? 0.4 : 1.0)
        if (d > big) big = d
        tgt[i] = to[i]
    }
    moveN = Math.floor(big / vmax() * 1.5) + 1
    moveT = 0
}

function setJoint(i: number, v: number) {          // a slider moved
    if (mode != MANUAL) stopAll()
    moveN = 0
    let t = tgt.slice(0)
    t[i] = clamp(v, J_MIN[i], J_MAX[i])
    if (poseSafe(t)) tgt[i] = t[i]
    else beepErr()
}

function goHome() {
    stopAll()
    startMove(HOME)
}

function nextStep() {                               // play / demo
    let q: number[] = []
    if (mode == DEMOING) {
        if (seqIdx >= DEMO.length) seqIdx = 0
        for (let i = 0; i < 5; i++) q.push(DEMO[seqIdx][i])
        pauseMs = DEMO[seqIdx][5]
    } else {
        if (seqIdx * 5 >= poses.length) seqIdx = 0
        for (let i = 0; i < 5; i++) q.push(poses[seqIdx * 5 + i])
        pauseMs = 300
    }
    seqIdx++
    startMove(q)
}

function startPlay() {
    stopAll()
    if (poses.length == 0) {
        beepErr()
        return
    }
    mode = PLAY
    seqIdx = 0
    beep(80, 2600)
    nextStep()
}

function startDemo() {
    stopAll()
    mode = DEMOING
    seqIdx = 0
    beep(80, 2600)
    nextStep()
}

function startTest() {
    stopAll()
    startMove(HOME)
    mode = TESTING
    testJ = 0
    testPhase = 0
}

function testStep() {
    let q = HOME.slice(0)
    if (testPhase == 0) {
        beep(60, 1800 + 200 * testJ)
        q[testJ] += (testJ == 4 ? 40 : 20)
        testPhase = 1
    } else {
        testPhase = 0
        testJ++
        if (testJ >= 5) {
            mode = MANUAL
            beep(60, 2200)
        }
    }
    startMove(q)
    pauseMs = 500
}

function tick(now: number) {
    let next = [0, 0, 0, 0, 0]
    if (moveN > 0) {                                // smooth move
        moveT++
        const s = ease(moveT / moveN)
        for (let i = 0; i < 5; i++) next[i] = from[i] + (to[i] - from[i]) * s
        if (moveT >= moveN) {
            moveN = 0
            holdTill = now + pauseMs
            pauseMs = 0
        }
    } else {
        if (mode != MANUAL && now >= holdTill) {
            if (mode == TESTING) testStep()
            else nextStep()
            return
        }
        const m = vmax()
        for (let i = 0; i < 5; i++) {
            const step = m * (i == 4 ? 2.5 : 1.0)
            next[i] = cur[i] + clamp(tgt[i] - cur[i], -step, step)
        }
    }
    let moved = false
    for (let i = 0; i < 5; i++) if (next[i] != cur[i]) moved = true
    if (!moved) return
    if (!poseSafe(next) && poseSafe(cur)) {         // never move into the table, the base or itself
        beepErr()
        stopAll()
        return
    }
    for (let i = 0; i < 5; i++) cur[i] = next[i]
    writeServos()
}

// ---------------- commands ----------------
function handle(c: string) {
    if (c == "H") goHome()
    else if (c == "O") setJoint(4, 100)
    else if (c == "C") setJoint(4, 0)
    else if (c == "R") recordPose()
    else if (c == "P") {
        if (mode == PLAY) stopAll()
        else startPlay()
    }
    else if (c == "X") stopAll()
    else if (c == "Z") clearPoses()
    else if (c == "D") {
        if (mode == DEMOING) stopAll()
        else startDemo()
    }
    else if (c == "T") startTest()
    else if (c == "K") {                            // servos to the middle (gripper half open)
        stopAll()
        startMove(HOME)
    }
    else if (c == "#") beep(40, 2600)               // the app says hello
}

function numberCmd(c: string, v: number) {
    if (c == "b") setJoint(0, v)
    else if (c == "s") setJoint(1, v)
    else if (c == "e") setJoint(2, v)
    else if (c == "w") setJoint(3, v)
    else if (c == "g") setJoint(4, v)
    else if (c == "v") speedLvl = clamp(v, 1, 9)
}

// A line from the phone: "b120", "H", "v7" ... (a number command takes the digits that follow it)
function handleLine(s: string) {
    let numCmd = ""
    let num = 0
    let haveNum = false
    for (let k = 0; k <= s.length; k++) {
        const c = k < s.length ? s.charAt(k) : "\n"
        if (numCmd != "") {
            if (c >= "0" && c <= "9") {
                num = Math.min(num * 10 + (c.charCodeAt(0) - 48), 999)
                haveNum = true
                continue
            }
            if (haveNum) numberCmd(numCmd, num)
            numCmd = ""
            num = 0
            haveNum = false
        }
        if (c == "b" || c == "s" || c == "e" || c == "w" || c == "g" || c == "v") numCmd = c
        else if (c != "\n" && c != "\r" && c != " ") handle(c)
    }
}

// ---------------- Bluetooth (whole lines, because of the number commands) ----------------
let connected = false
bluetooth.startUartService()
bluetooth.onBluetoothConnected(function () {
    connected = true
})
bluetooth.onBluetoothDisconnected(function () {
    connected = false
    stopAll()                                       // link lost: freeze
})
bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
    handleLine(bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine)))
})

function telemetry() {
    if (!connected) return
    let s = "T"
    for (let i = 0; i < 5; i++) s += "," + Math.round(tgt[i])
    s += "," + Math.idiv(poses.length, 5) + "," + mode
    bluetooth.uartWriteString(s + "\n")
}

// ---------------- micro:bit display + buttons ----------------
let shown = -1
function face() {
    let f = 0
    if (mode == DEMOING) f = 1
    else if (mode == PLAY) f = 2
    else if (mode == TESTING) f = 3
    else if (connected) f = 4
    if (f == shown) return
    shown = f
    if (f == 0) basic.showIcon(IconNames.Asleep)
    else if (f == 1) basic.showIcon(IconNames.Diamond)
    else if (f == 2) basic.showIcon(IconNames.Rollerskate)
    else if (f == 3) basic.showIcon(IconNames.Target)
    else basic.showIcon(IconNames.Yes)
}

input.onButtonPressed(Button.A, function () { handle("H") })
input.onButtonPressed(Button.B, function () { handle("D") })
input.onButtonPressed(Button.AB, function () { handle("R") })

// ============================================================================ start
drv.init()
writeServos()                                       // all 5 at home, one write
beepOk()
basic.pause(120)
beep(60, 2600)

// the 50 Hz motion loop
control.inBackground(function () {
    let next = control.millis()
    while (true) {
        next += TICK_MS
        tick(control.millis())
        const wait = next - control.millis()
        if (wait > 0) basic.pause(wait)
        else next = control.millis()
    }
})

// telemetry and the face, 3 x per second
basic.forever(function () {
    telemetry()
    face()
    basic.pause(TELE_MS)
})
