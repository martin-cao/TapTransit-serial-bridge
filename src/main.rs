use serialport::{DataBits, FlowControl, Parity, StopBits};
use std::env;
use std::io::{self, Read, Write};
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};
use std::time::Duration;

const FRAME_HEADER: [u8; 2] = [0xAA, 0x55];
const FRAME_VERSION: u8 = 0x01;

const MSG_CARD_DETECTED: u8 = 0x01;
const MSG_CARD_ACK: u8 = 0x02;
const MSG_CARD_WRITE_REQ: u8 = 0x06;
const MSG_CARD_WRITE_RESULT: u8 = 0x07;

const CARD_DATA_LEN: usize = 32;

/// 串口桥接工具配置。
struct Config {
    port_a: String,
    port_b: String,
    baud: u32,
    timeout_ms: u64,
    decode: bool,
}

/// 输出命令行使用说明。
fn print_usage() {
    eprintln!("taptransit-serial-bridge");
    eprintln!("Usage:");
    eprintln!("  taptransit-serial-bridge [--port-a <path>] [--port-b <path>] [--baud <rate>] [--timeout-ms <ms>] [--decode <0|1>]");
    eprintln!();
    eprintln!("Defaults:");
    eprintln!("  --port-a /dev/tty.usbserial-21440");
    eprintln!("  --port-b /dev/tty.usbserial-A603JGMB");
    eprintln!("  --baud 115200");
    eprintln!("  --timeout-ms 20");
    eprintln!("  --decode 1");
}

/// 解析命令行参数，构建运行配置。
fn parse_args() -> Result<Config, String> {
    let mut cfg = Config {
        port_a: "/dev/tty.usbserial-21440".to_string(),
        port_b: "/dev/tty.usbserial-A603JGMB".to_string(),
        baud: 115200,
        timeout_ms: 20,
        decode: true,
    };

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--port-a" | "-a" => {
                cfg.port_a = args
                    .next()
                    .ok_or_else(|| "Missing value for --port-a".to_string())?;
            }
            "--port-b" | "-b" => {
                cfg.port_b = args
                    .next()
                    .ok_or_else(|| "Missing value for --port-b".to_string())?;
            }
            "--baud" => {
                let val = args
                    .next()
                    .ok_or_else(|| "Missing value for --baud".to_string())?;
                cfg.baud = val
                    .parse::<u32>()
                    .map_err(|_| "Invalid value for --baud".to_string())?;
            }
            "--timeout-ms" => {
                let val = args
                    .next()
                    .ok_or_else(|| "Missing value for --timeout-ms".to_string())?;
                cfg.timeout_ms = val
                    .parse::<u64>()
                    .map_err(|_| "Invalid value for --timeout-ms".to_string())?;
            }
            "--decode" => {
                let val = args
                    .next()
                    .ok_or_else(|| "Missing value for --decode".to_string())?;
                cfg.decode = match val.as_str() {
                    "1" | "true" | "on" => true,
                    "0" | "false" | "off" => false,
                    _ => return Err("Invalid value for --decode (use 0/1)".to_string()),
                };
            }
            "--help" | "-h" => {
                print_usage();
                std::process::exit(0);
            }
            other => {
                return Err(format!("Unknown argument: {other}"));
            }
        }
    }

    Ok(cfg)
}

#[derive(Clone, Debug)]
struct Frame {
    msg_type: u8,
    flags: u8,
    payload: Vec<u8>,
}

#[derive(Clone, Debug)]
enum FrameError {
    BadHeader,
    BadVersion,
    BadLength,
    BadChecksum,
}

fn checksum16(data: &[u8]) -> u16 {
    data.iter().fold(0u16, |acc, b| acc.wrapping_add(*b as u16))
}

fn decode_frame(data: &[u8]) -> Result<Frame, FrameError> {
    if data.len() < 2 + 1 + 2 + 1 + 1 + 2 {
        return Err(FrameError::BadLength);
    }
    if data[0..2] != FRAME_HEADER {
        return Err(FrameError::BadHeader);
    }
    if data[2] != FRAME_VERSION {
        return Err(FrameError::BadVersion);
    }
    let length = u16::from_le_bytes([data[3], data[4]]) as usize;
    let expected = 2 + 1 + 2 + length + 2;
    if data.len() != expected {
        return Err(FrameError::BadLength);
    }
    let checksum = u16::from_le_bytes([data[expected - 2], data[expected - 1]]);
    let computed = checksum16(&data[2..expected - 2]);
    if checksum != computed {
        return Err(FrameError::BadChecksum);
    }
    Ok(Frame {
        msg_type: data[5],
        flags: data[6],
        payload: data[7..expected - 2].to_vec(),
    })
}

struct FrameReader {
    buffer: Vec<u8>,
    expected_len: Option<usize>,
}

impl FrameReader {
    fn new() -> Self {
        Self {
            buffer: Vec::with_capacity(256),
            expected_len: None,
        }
    }

    fn push(&mut self, byte: u8) -> Option<Result<Frame, FrameError>> {
        self.buffer.push(byte);

        if self.buffer.len() == 1 && self.buffer[0] != FRAME_HEADER[0] {
            self.reset();
            return None;
        }
        if self.buffer.len() == 2 && self.buffer[1] != FRAME_HEADER[1] {
            self.reset();
            return None;
        }
        if self.buffer.len() == 3 && self.buffer[2] != FRAME_VERSION {
            let err = FrameError::BadVersion;
            self.reset();
            return Some(Err(err));
        }

        if self.buffer.len() == 5 {
            let len = u16::from_le_bytes([self.buffer[3], self.buffer[4]]) as usize;
            self.expected_len = Some(2 + 1 + 2 + len + 2);
        }

        if let Some(expected) = self.expected_len {
            if self.buffer.len() == expected {
                let frame = decode_frame(&self.buffer);
                self.reset();
                return Some(frame);
            }
            if self.buffer.len() > expected {
                let err = FrameError::BadLength;
                self.reset();
                return Some(Err(err));
            }
        }

        None
    }

    fn reset(&mut self) {
        self.buffer.clear();
        self.expected_len = None;
    }
}

#[derive(Clone, Debug)]
struct CardDetected {
    card_id: String,
    tap_time: u64,
    reader_id: u16,
    card_data: Vec<u8>,
}

fn read_u16(data: &[u8], cursor: &mut usize) -> Option<u16> {
    if *cursor + 2 > data.len() {
        return None;
    }
    let v = u16::from_le_bytes([data[*cursor], data[*cursor + 1]]);
    *cursor += 2;
    Some(v)
}

fn read_u32(data: &[u8], cursor: &mut usize) -> Option<u32> {
    if *cursor + 4 > data.len() {
        return None;
    }
    let v = u32::from_le_bytes([
        data[*cursor],
        data[*cursor + 1],
        data[*cursor + 2],
        data[*cursor + 3],
    ]);
    *cursor += 4;
    Some(v)
}

fn read_string_u8(data: &[u8], cursor: &mut usize) -> Option<String> {
    if *cursor >= data.len() {
        return None;
    }
    let len = data[*cursor] as usize;
    *cursor += 1;
    if *cursor + len > data.len() {
        return None;
    }
    let s = String::from_utf8_lossy(&data[*cursor..*cursor + len]).to_string();
    *cursor += len;
    Some(s)
}

fn read_bytes_u16(data: &[u8], cursor: &mut usize) -> Option<Vec<u8>> {
    let len = read_u16(data, cursor)? as usize;
    if *cursor + len > data.len() {
        return None;
    }
    let out = data[*cursor..*cursor + len].to_vec();
    *cursor += len;
    Some(out)
}

fn decode_card_detected(payload: &[u8]) -> Option<CardDetected> {
    let mut cursor = 0;
    let card_id = read_string_u8(payload, &mut cursor)?;
    let tap_time = read_u32(payload, &mut cursor)? as u64;
    let reader_id = read_u16(payload, &mut cursor)?;
    let card_data = read_bytes_u16(payload, &mut cursor)?;
    Some(CardDetected {
        card_id,
        tap_time,
        reader_id,
        card_data,
    })
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum CardDataParseError {
    BadLength,
    BadMagic,
    BadVersion,
    BadUidLen,
    BadCrc,
}

fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

fn parse_balance_cents(card_data: &[u8]) -> Result<u32, CardDataParseError> {
    if card_data.len() < CARD_DATA_LEN {
        return Err(CardDataParseError::BadLength);
    }
    if &card_data[0..2] != b"TT" {
        return Err(CardDataParseError::BadMagic);
    }
    if card_data[2] != 1 {
        return Err(CardDataParseError::BadVersion);
    }
    if card_data[3] != 4 {
        return Err(CardDataParseError::BadUidLen);
    }
    let stored_crc = u16::from_le_bytes([card_data[30], card_data[31]]);
    let computed = crc16_ccitt(&card_data[..30]);
    if stored_crc != computed {
        return Err(CardDataParseError::BadCrc);
    }
    Ok(u32::from_le_bytes([
        card_data[12],
        card_data[13],
        card_data[14],
        card_data[15],
    ]))
}

fn decode_write_req(payload: &[u8]) -> Option<(String, Vec<u8>, u8, u8)> {
    let mut cursor = 0;
    let card_id = read_string_u8(payload, &mut cursor)?;
    if cursor >= payload.len() {
        return None;
    }
    let data_len = payload[cursor] as usize;
    cursor += 1;
    if cursor + data_len + 2 > payload.len() {
        return None;
    }
    let data = payload[cursor..cursor + data_len].to_vec();
    cursor += data_len;
    let block_start = payload[cursor];
    let block_count = payload[cursor + 1];
    Some((card_id, data, block_start, block_count))
}

fn msg_name(msg_type: u8) -> &'static str {
    match msg_type {
        MSG_CARD_DETECTED => "CARD_DETECTED",
        MSG_CARD_ACK => "CARD_ACK",
        MSG_CARD_WRITE_REQ => "CARD_WRITE_REQ",
        MSG_CARD_WRITE_RESULT => "CARD_WRITE_RESULT",
        _ => "UNKNOWN",
    }
}

fn hex_prefix(bytes: &[u8], max_len: usize) -> String {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let take_len = bytes.len().min(max_len);
    let mut out = String::with_capacity(take_len * 2);
    for &b in &bytes[..take_len] {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0F) as usize] as char);
    }
    out
}

fn print_decoded(direction: &str, frame: &Frame) {
    match frame.msg_type {
        MSG_CARD_DETECTED => {
            if let Some(evt) = decode_card_detected(&frame.payload) {
                let balance = match parse_balance_cents(&evt.card_data) {
                    Ok(cents) => format!("balance_cents={cents} (¥{:.2})", (cents as f64) / 100.0),
                    Err(e) => format!(
                        "balance_parse_err={:?} card_data_prefix={}",
                        e,
                        hex_prefix(&evt.card_data, 16)
                    ),
                };
                println!(
                    "[{direction}][DECODE] CARD_DETECTED card_id={} reader_id={} tap_time={} card_data_len={} {balance}",
                    evt.card_id,
                    evt.reader_id,
                    evt.tap_time,
                    evt.card_data.len()
                );
            } else {
                println!("[{direction}][DECODE] CARD_DETECTED (decode failed)");
            }
        }
        MSG_CARD_WRITE_REQ => {
            if let Some((card_id, data, block_start, block_count)) = decode_write_req(&frame.payload)
            {
                let balance = match parse_balance_cents(&data) {
                    Ok(cents) => format!("balance_cents={cents} (¥{:.2})", (cents as f64) / 100.0),
                    Err(e) => format!("balance_parse_err={:?} data_prefix={}", e, hex_prefix(&data, 16)),
                };
                println!(
                    "[{direction}][DECODE] CARD_WRITE_REQ card_id={} block_start={} block_count={} data_len={} {balance}",
                    card_id,
                    block_start,
                    block_count,
                    data.len()
                );
            } else {
                println!("[{direction}][DECODE] CARD_WRITE_REQ (decode failed)");
            }
        }
        MSG_CARD_WRITE_RESULT => {
            if frame.payload.len() >= 4 {
                println!(
                    "[{direction}][DECODE] CARD_WRITE_RESULT result={} error_code={} block_start={} block_count={}",
                    frame.payload[0], frame.payload[1], frame.payload[2], frame.payload[3]
                );
            } else {
                println!("[{direction}][DECODE] CARD_WRITE_RESULT (short payload)");
            }
        }
        MSG_CARD_ACK => {
            if frame.payload.len() >= 4 {
                println!(
                    "[{direction}][DECODE] CARD_ACK result={} beep={} display={} write_flag={}",
                    frame.payload[0], frame.payload[1], frame.payload[2], frame.payload[3]
                );
            } else {
                println!("[{direction}][DECODE] CARD_ACK (short payload)");
            }
        }
        other => {
            println!(
                "[{direction}][DECODE] {} (0x{:02X}) flags=0x{:02X} payload_len={}",
                msg_name(other),
                other,
                frame.flags,
                frame.payload.len()
            );
        }
    }
}

/// 打开并配置串口参数（8N1，无流控）。
fn open_port(
    name: &str,
    baud: u32,
    timeout: Duration,
) -> serialport::Result<Box<dyn serialport::SerialPort>> {
    serialport::new(name, baud)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None)
        .timeout(timeout)
        .open()
}

/// 将原始字节格式化为“HEX | ASCII”便于调试查看。
fn format_bytes(bytes: &[u8]) -> String {
    let mut hex = String::with_capacity(bytes.len() * 3);
    let mut ascii = String::with_capacity(bytes.len());
    for &b in bytes {
        hex.push_str(&format!("{:02X} ", b));
        if b.is_ascii_graphic() || b == b' ' {
            ascii.push(b as char);
        } else {
            ascii.push('.');
        }
    }
    format!("{}|{}", hex.trim_end(), ascii)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // 解析配置并处理异常参数
    let cfg = match parse_args() {
        Ok(cfg) => cfg,
        Err(msg) => {
            eprintln!("{msg}");
            print_usage();
            std::process::exit(2);
        }
    };

    let timeout = Duration::from_millis(cfg.timeout_ms);
    let mut port_a: Option<Box<dyn serialport::SerialPort>> = None;
    let mut port_b: Option<Box<dyn serialport::SerialPort>> = None;

    println!(
        "Bridge started: {} <-> {} @ {} baud (timeout {}ms)",
        cfg.port_a, cfg.port_b, cfg.baud, cfg.timeout_ms
    );
    if cfg.decode {
        println!("AA55 decode: ON (prints decoded frames)");
    } else {
        println!("AA55 decode: OFF");
    }
    println!("Press Ctrl+C to stop.");

    // Ctrl+C 优雅退出
    let running = Arc::new(AtomicBool::new(true));
    let running_flag = running.clone();
    ctrlc::set_handler(move || {
        running_flag.store(false, Ordering::SeqCst);
    })?;

    // 读写缓冲区
    let mut buf_a = vec![0u8; 1024];
    let mut buf_b = vec![0u8; 1024];

    let mut a_to_b_reader = FrameReader::new();
    let mut b_to_a_reader = FrameReader::new();

    while running.load(Ordering::SeqCst) {
        // 连接 A 端口（若断开则重连）
        if port_a.is_none() {
            match open_port(&cfg.port_a, cfg.baud, timeout) {
                Ok(port) => {
                    println!("Connected A: {}", cfg.port_a);
                    port_a = Some(port);
                }
                Err(err) => {
                    eprintln!("Waiting for {}: {}", cfg.port_a, err);
                    std::thread::sleep(Duration::from_millis(500));
                    continue;
                }
            }
        }

        // 连接 B 端口（若断开则重连）
        if port_b.is_none() {
            match open_port(&cfg.port_b, cfg.baud, timeout) {
                Ok(port) => {
                    println!("Connected B: {}", cfg.port_b);
                    port_b = Some(port);
                }
                Err(err) => {
                    eprintln!("Waiting for {}: {}", cfg.port_b, err);
                    std::thread::sleep(Duration::from_millis(500));
                    continue;
                }
            }
        }

        let (Some(port_a_handle), Some(port_b_handle)) = (port_a.as_mut(), port_b.as_mut()) else {
            std::thread::sleep(Duration::from_millis(10));
            continue;
        };

        // 记录本轮是否有数据流动，用于空闲时短暂休眠
        let mut did_work = false;
        let mut drop_a = false;
        let mut drop_b = false;

        // A -> B 转发
        match port_a_handle.read(&mut buf_a) {
            Ok(n) if n > 0 => {
                did_work = true;
                if let Err(err) = port_b_handle.write_all(&buf_a[..n]) {
                    eprintln!("Write error on {}: {}", cfg.port_b, err);
                    drop_b = true;
                } else if let Err(err) = port_b_handle.flush() {
                    eprintln!("Flush error on {}: {}", cfg.port_b, err);
                    drop_b = true;
                }
                println!("[A->B] {}", format_bytes(&buf_a[..n]));
                if cfg.decode {
                    for &byte in &buf_a[..n] {
                        if let Some(res) = a_to_b_reader.push(byte) {
                            match res {
                                Ok(frame) => print_decoded("A->B", &frame),
                                Err(err) => println!("[A->B][DECODE] frame error: {:?}", err),
                            }
                        }
                    }
                }
            }
            Ok(_) => {}
            Err(ref e) if e.kind() == io::ErrorKind::TimedOut => {}
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => {}
            Err(e) => {
                eprintln!("Read error on {}: {}", cfg.port_a, e);
                drop_a = true;
            }
        }

        // B -> A 转发
        match port_b_handle.read(&mut buf_b) {
            Ok(n) if n > 0 => {
                did_work = true;
                if let Err(err) = port_a_handle.write_all(&buf_b[..n]) {
                    eprintln!("Write error on {}: {}", cfg.port_a, err);
                    drop_a = true;
                } else if let Err(err) = port_a_handle.flush() {
                    eprintln!("Flush error on {}: {}", cfg.port_a, err);
                    drop_a = true;
                }
                println!("[B->A] {}", format_bytes(&buf_b[..n]));
                if cfg.decode {
                    for &byte in &buf_b[..n] {
                        if let Some(res) = b_to_a_reader.push(byte) {
                            match res {
                                Ok(frame) => print_decoded("B->A", &frame),
                                Err(err) => println!("[B->A][DECODE] frame error: {:?}", err),
                            }
                        }
                    }
                }
            }
            Ok(_) => {}
            Err(ref e) if e.kind() == io::ErrorKind::TimedOut => {}
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => {}
            Err(e) => {
                eprintln!("Read error on {}: {}", cfg.port_b, e);
                drop_b = true;
            }
        }

        // 如果端口出错，标记为断开并等待重连
        if drop_a {
            eprintln!("Disconnected A: {}", cfg.port_a);
            port_a = None;
        }
        if drop_b {
            eprintln!("Disconnected B: {}", cfg.port_b);
            port_b = None;
        }

        // 无数据时短暂休眠，降低 CPU 占用
        if !did_work {
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    println!("Bridge stopped.");
    Ok(())
}
