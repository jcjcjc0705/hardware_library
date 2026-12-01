// Arduino Mega 2560 as a USB hub for UART and analog sensors (mega_hub README). It knows no sensor: the
// computer sets which UARTs run at which baud and which analog pins are read. Each UART's bytes go to the
// computer as they come in, timed; each analog pin as millivolts. Over the Mega's own USB serial port (its
// CH340 or 16U2), 500000 baud.
//
//   Serial1  RX1 D19, TX1 D18      Serial2  RX2 D17, TX2 D16      Serial3  RX3 D15, TX3 D14
//   A0-A15   0-5 V (the ADC's reference is the Mega's 5 V supply)
//
// Packets (protocol 3, the sensor hub protocol: another board that speaks it works with the same node and
// tools):
//
//   AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
//
// all little-endian; t_us: the Mega's time (us since it started) of the data's first byte; crc: CRC-16/CCITT
// (poly 0x1021, init 0xFFFF) over type..payload.
//
//   type 1  version  source 255   protocol u8, then "mega_hub <version> <build time>"
//   type 2  status   source 255   once a second (Status below)
//   type 16 UART     source 1-3   bytes from that Serial as they came in; t_us: the first one's
//   type 32 analog   source 0     seq u8, the pins u16 (bit n: An), then u16 mV for each, lowest pin first;
//                                 t_us: the newest read
//
// Commands from the computer: AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16 (crc over cmd..payload,
// len up to 256):
//
//   0x80 UART write   target 1-3   the payload out on that UART as it is
//   0x81 version
//   0x82 UART set     target 1-3   baud u32: start that UART at it; 0 stops it and lets go of its pins
//   0x83 analog set                pins u16, sample_ms u16, period_ms u16: read the pins every sample_ms,
//                                  send every period_ms the median of each one's last 3 reads (drops the read
//                                  taken while a sensor's output changed); pins 0 stops
//
// After a start nothing runs: every UART is stopped and no pin is read until the computer says so.
//
// A UART byte is timed when the loop reads it, less the bytes still waiting behind it (one byte: 10 bits at
// the baud). A UART's bytes go out once 96 have gathered, or once none has come for 3 byte times, so the
// bytes of one packet came one right after the other: the n-th one's time is t_us + n byte times.
//
// Opening the USB port restarts the Mega (the USB chip's DTR drives RESET): packets start about 2 s later,
// with a version packet.
#include <util/crc16.h>

#define FW_VERSION "0.3.0"
const uint8_t PROTOCOL = 3;
const unsigned long USB_BAUD = 500000;
const uint32_t ADC_MV = 5000;                        // the ADC's reference: the Mega's 5 V supply (mV), 1023 at it
const uint8_t N_UART = 3;
const uint8_t N_PIN = 16;
const uint16_t CHUNK = 96;                           // a UART's bytes sent at most this many at a time

enum { SRC_ANALOG = 0, SRC_BOARD = 255 };
enum { PKT_VERSION = 1, PKT_STATUS = 2, PKT_UART = 16, PKT_ANALOG = 32 };
enum { CMD_UART_WRITE = 0x80, CMD_VERSION = 0x81, CMD_UART_SET = 0x82, CMD_ANALOG_SET = 0x83 };

// ---------------------------------------------------------------- types (before any function: the
// Arduino build puts its generated prototypes there)
struct Uart {
  HardwareSerial *port;
  uint32_t baud;                  // 0: stopped
  uint32_t byte_us;               // one byte at the baud: 10 bits
  uint8_t in[CHUNK];              // bytes gathered for the next packet
  uint16_t in_n;
  uint64_t in_t;                  // the first one's time
  uint64_t last_t;                // the newest one's time
  uint8_t out[300];               // waiting to go out on the UART (commands)
  uint16_t out_pos, out_len;
  uint32_t bytes, packets;        // bytes read, packets sent
  uint32_t full;                  // times its 64-byte input buffer was found full: bytes were lost
};

struct UartStatus {
  uint32_t baud, bytes, packets, full;
} __attribute__((packed));

struct Status {
  uint8_t protocol;
  uint32_t uptime_ms;
  UartStatus uart[N_UART];
  uint16_t pins, sample_ms, period_ms;
  uint32_t analog_packets;
  uint32_t cmds_ok, cmds_bad;
} __attribute__((packed));

Uart uarts[N_UART];

// micros() as 64 bits (it wraps every 71 minutes); called every loop
static uint64_t now_us() {
  static uint32_t last, high;
  uint32_t t = micros();
  if (t < last) high++;
  last = t;
  return ((uint64_t)high << 32) | t;
}

// ---------------------------------------------------------------- packets out
static uint16_t seq;

static uint16_t crc_add(uint16_t crc, const uint8_t *p, uint16_t n) {
  while (n--) crc = _crc_xmodem_update(crc, *p++);      // poly 0x1021, MSB first
  return crc;
}

static void send_packet(uint8_t type, uint8_t source, uint64_t t_us, const uint8_t *payload, uint16_t len) {
  uint8_t head[16] = {0xAA, 0x55, type, source, (uint8_t)seq, (uint8_t)(seq >> 8)};
  for (uint8_t i = 0; i < 8; i++) head[6 + i] = (uint8_t)(t_us >> (8 * i));
  head[14] = (uint8_t)len;
  head[15] = (uint8_t)(len >> 8);
  uint16_t crc = crc_add(crc_add(0xFFFF, head + 2, 14), payload, len);
  uint8_t tail[2] = {(uint8_t)crc, (uint8_t)(crc >> 8)};
  Serial.write(head, sizeof head);
  Serial.write(payload, len);
  Serial.write(tail, sizeof tail);
  seq++;
}

static void send_version() {
  char text[64];
  text[0] = PROTOCOL;
  int n = snprintf(text + 1, sizeof text - 1, "mega_hub %s %s %s", FW_VERSION, __DATE__, __TIME__);
  send_packet(PKT_VERSION, SRC_BOARD, now_us(), (const uint8_t *)text, (uint16_t)(n + 1));
}

// ---------------------------------------------------------------- UARTs
static void uart_flush(uint8_t i) {
  Uart &u = uarts[i];
  if (!u.in_n) return;
  send_packet(PKT_UART, i + 1, u.in_t, u.in, u.in_n);
  u.packets++;
  u.in_n = 0;
}

static void uart_set(uint8_t i, uint32_t baud) {
  Uart &u = uarts[i];
  uart_flush(i);
  if (u.baud) u.port->end();
  u.baud = baud;
  u.out_pos = u.out_len = 0;
  if (baud) {
    u.byte_us = 10000000UL / baud;
    u.port->begin(baud);
  }
}

static bool uart_queue(uint8_t i, const uint8_t *p, uint16_t n) {
  Uart &u = uarts[i];
  if (!u.baud || u.out_len + n > sizeof u.out) return false;
  memcpy(u.out + u.out_len, p, n);
  u.out_len += n;
  return true;
}

static void uart_poll(uint8_t i) {
  Uart &u = uarts[i];
  if (!u.baud) return;
  int waiting = u.port->available();
  if (waiting >= SERIAL_RX_BUFFER_SIZE - 1) u.full++;
  while (waiting > 0) {
    uint8_t b = u.port->read();
    waiting = u.port->available();
    u.bytes++;
    // b came in before the bytes still waiting behind it
    uint64_t t = now_us() - (uint32_t)waiting * u.byte_us - u.byte_us / 2;
    if (u.in_n && t - u.last_t > 3 * u.byte_us) uart_flush(i);      // a gap: a packet's bytes come one after the other
    if (!u.in_n) u.in_t = t;
    u.in[u.in_n++] = b;
    u.last_t = t;
    if (u.in_n == CHUNK) uart_flush(i);
  }
  if (u.in_n && now_us() - u.last_t > 3 * u.byte_us) uart_flush(i);
  // out without blocking: only what fits in the UART's output buffer now
  int room = u.port->availableForWrite();
  while (room-- > 0 && u.out_pos < u.out_len) u.port->write(u.out[u.out_pos++]);
  if (u.out_pos == u.out_len) u.out_pos = u.out_len = 0;
}

// ---------------------------------------------------------------- analog pins
uint16_t pins, sample_ms, period_ms;
uint16_t reads[N_PIN][3];
uint8_t slot, analog_seq;
uint64_t analog_t, next_sample, next_send;           // analog_t: the newest read
uint32_t analog_packets;

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}

static void analog_sample(uint64_t now) {
  for (uint8_t p = 0; p < N_PIN; p++)
    if (pins & (1u << p)) reads[p][slot] = analogRead(A0 + p);
  slot = (slot + 1) % 3;
  analog_t = now;
}

static void analog_set(uint16_t new_pins, uint16_t new_sample_ms, uint16_t new_period_ms) {
  pins = new_pins;
  sample_ms = new_sample_ms ? new_sample_ms : 1;
  period_ms = new_period_ms ? new_period_ms : 1;
  uint64_t now = now_us();
  if (pins)
    for (uint8_t k = 0; k < 3; k++) analog_sample(now);
  next_sample = now + 1000UL * sample_ms;
  next_send = now + 1000UL * period_ms;
}

static void analog_send() {
  uint8_t p[3 + 2 * N_PIN];
  uint8_t n = 0;
  p[n++] = analog_seq++;
  p[n++] = (uint8_t)pins;
  p[n++] = (uint8_t)(pins >> 8);
  for (uint8_t i = 0; i < N_PIN; i++) {
    if (!(pins & (1u << i))) continue;
    uint16_t v = median3(reads[i][0], reads[i][1], reads[i][2]);
    uint16_t mv = (uint16_t)((uint32_t)v * ADC_MV / 1023);
    p[n++] = (uint8_t)mv;
    p[n++] = (uint8_t)(mv >> 8);
  }
  send_packet(PKT_ANALOG, SRC_ANALOG, analog_t, p, n);
  analog_packets++;
}

// ---------------------------------------------------------------- commands from the computer
struct {
  uint8_t buf[6 + 256 + 2];
  uint16_t n, len;
} cmd;
uint32_t cmds_ok, cmds_bad;

static uint32_t u32_at(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t u16_at(const uint8_t *p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

static void cmd_poll() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if ((cmd.n == 0 && b != 0xAA) || (cmd.n == 1 && b != 0x55)) {
      cmd.n = (b == 0xAA);
      if (cmd.n) cmd.buf[0] = b;
      continue;
    }
    cmd.buf[cmd.n++] = b;
    if (cmd.n == 6) {
      cmd.len = (uint16_t)(cmd.buf[4] | (cmd.buf[5] << 8));
      if (cmd.len > 256) {
        cmds_bad++;
        cmd.n = 0;
      }
      continue;
    }
    if (cmd.n < 6 || cmd.n < 8u + cmd.len) continue;
    cmd.n = 0;
    uint16_t crc = (uint16_t)(cmd.buf[6 + cmd.len] | (cmd.buf[7 + cmd.len] << 8));
    if (crc != crc_add(0xFFFF, cmd.buf + 2, 4 + cmd.len)) {
      cmds_bad++;
      continue;
    }
    uint8_t type = cmd.buf[2], target = cmd.buf[3];
    const uint8_t *payload = cmd.buf + 6;
    bool uart = target >= 1 && target <= N_UART;
    bool done = false;
    if (type == CMD_UART_WRITE && uart) {
      done = uart_queue(target - 1, payload, cmd.len);
    } else if (type == CMD_VERSION) {
      send_version();
      done = true;
    } else if (type == CMD_UART_SET && uart && cmd.len == 4) {
      uart_set(target - 1, u32_at(payload));
      done = true;
    } else if (type == CMD_ANALOG_SET && cmd.len == 6) {
      analog_set(u16_at(payload), u16_at(payload + 2), u16_at(payload + 4));
      done = true;
    }
    if (done) cmds_ok++; else cmds_bad++;
  }
}

// ---------------------------------------------------------------- status, once a second
static void send_status(uint64_t now) {
  Status s = {};
  s.protocol = PROTOCOL;
  s.uptime_ms = (uint32_t)(now / 1000);
  for (uint8_t i = 0; i < N_UART; i++) {
    s.uart[i].baud = uarts[i].baud;
    s.uart[i].bytes = uarts[i].bytes;
    s.uart[i].packets = uarts[i].packets;
    s.uart[i].full = uarts[i].full;
  }
  s.pins = pins;
  s.sample_ms = sample_ms;
  s.period_ms = period_ms;
  s.analog_packets = analog_packets;
  s.cmds_ok = cmds_ok;
  s.cmds_bad = cmds_bad;
  send_packet(PKT_STATUS, SRC_BOARD, now, (const uint8_t *)&s, sizeof s);
}

// ---------------------------------------------------------------- main
uint64_t next_status;

void setup() {
  Serial.begin(USB_BAUD);
  uarts[0].port = &Serial1;
  uarts[1].port = &Serial2;
  uarts[2].port = &Serial3;
  next_status = now_us() + 1000000;
  send_version();
}

void loop() {
  for (uint8_t i = 0; i < N_UART; i++) uart_poll(i);
  cmd_poll();
  uint64_t now = now_us();
  if (pins && now >= next_sample) {
    next_sample += 1000UL * sample_ms;
    if (next_sample < now) next_sample = now + 1000UL * sample_ms;       // fell behind: no burst
    analog_sample(now);
  }
  if (pins && now >= next_send) {
    next_send += 1000UL * period_ms;
    if (next_send < now) next_send = now + 1000UL * period_ms;
    analog_send();
  }
  if (now >= next_status) {
    next_status += 1000000;
    send_status(now);
  }
}
