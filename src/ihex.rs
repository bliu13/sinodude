use ihex::{create_object_file_representation, Reader, ReaderError, Record, WriterError};
use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
pub enum UnpackingError {
    #[error("Unsupported record type")]
    UnsupportedRecordType(Record),
    #[error("Error while parsing IHEX records")]
    Parsing(#[from] ReaderError),
    #[error("Address {addr:#06x} greater than binary size {size:#06x}")]
    AddressTooHigh { addr: usize, size: usize },
}

#[derive(Debug, Error, PartialEq)]
pub enum ConversionError {
    #[error("Error while unpacking IHEX into array")]
    Unpacking(#[from] UnpackingError),
    #[error("Errow while writing IHEX to string")]
    Serializing(#[from] WriterError),
}

pub fn to_ihex(byte_array: Vec<u8>) -> Result<String, ConversionError> {
    let mut result: Vec<Record> = vec![];
    // Data record offsets are 16-bit, so parts with more than 64 KiB of
    // memory need Extended Linear Address records to re-base the offsets
    // whenever the upper address word changes. Base 0 is the default, so no
    // record is emitted for the first block.
    let mut last_base = 0u16;
    for (i, chunk) in byte_array.chunks(16).enumerate() {
        let addr = i * 16;
        let base = (addr >> 16) as u16;
        if base != last_base {
            result.push(Record::ExtendedLinearAddress(base));
            last_base = base;
        }
        result.push(Record::Data {
            offset: (addr & 0xFFFF) as u16,
            value: chunk.to_vec(),
        });
    }
    result.push(Record::EndOfFile);
    create_object_file_representation(&result).map_err(ConversionError::from)
}

pub fn from_ihex(ihex_string: &str, max_length: usize) -> Result<Vec<u8>, ConversionError> {
    let mut reader = Reader::new(ihex_string);
    unpack_records(&mut reader, max_length).map_err(ConversionError::from)
}

fn unpack_records(
    records: &mut impl Iterator<Item = Result<Record, ReaderError>>,
    max_length: usize,
) -> Result<Vec<u8>, UnpackingError> {
    let mut result: Vec<u8> = vec![];
    // Upper 16 bits of the current address block, set by Extended Linear
    // Address records; data record offsets are relative to this base.
    let mut base: u32 = 0;
    for rec in records {
        match rec {
            Ok(rec) => match rec {
                Record::Data { offset, value } => {
                    let start_addr = base + offset as u32;
                    let end_addr = start_addr as usize + value.len();
                    if end_addr > max_length {
                        return Err(UnpackingError::AddressTooHigh {
                            addr: end_addr,
                            size: max_length,
                        });
                    }
                    if end_addr > result.len() {
                        result.resize(end_addr, 0);
                    }

                    for (n, b) in value.iter().enumerate() {
                        result[start_addr as usize + n] = *b;
                    }
                }
                Record::ExtendedSegmentAddress(_base) => {
                    return Err(UnpackingError::UnsupportedRecordType(rec))
                }
                // The payload is the upper 16 bits of the linear address.
                Record::ExtendedLinearAddress(new_base) => {
                    base = (new_base as u32) << 16;
                }
                Record::EndOfFile => break,
                Record::StartLinearAddress(_) | Record::StartSegmentAddress { .. } => {}
            },
            Err(err) => return Err(UnpackingError::Parsing(err)),
        }
    }
    Ok(result)
}

#[test]
fn test_from_ihex() {
    let result = from_ihex(
        ":100000000200660227BD010A32646402CB9053DA13\n:00000001FF",
        16,
    )
    .unwrap();
    let expected = vec![
        2, 0, 102, 2, 39, 189, 1, 10, 50, 100, 100, 2, 203, 144, 83, 218,
    ];
    assert_eq!(result, expected);
}

#[test]
fn test_from_ihex_address_start_at_0x0001() {
    let result = from_ihex(
        ":100010000200660227BD010A32646402CB9053DA03\n:00000001FF",
        32,
    );
    let mut expected: Vec<u8> = Vec::new();
    expected.resize(16, 0);
    expected.extend_from_slice(&[
        2, 0, 102, 2, 39, 189, 1, 10, 50, 100, 100, 2, 203, 144, 83, 218,
    ]);
    assert_eq!(result, Ok(expected));
}

#[test]
fn test_from_ihex_err_checksum_mismatch() {
    let result = from_ihex(
        ":100000000200660227BD010A32646402CB9053DA00\n:00000001FF",
        16,
    );
    let expected = Err(ConversionError::Unpacking(UnpackingError::Parsing(
        ReaderError::ChecksumMismatch(0x13, 0x00),
    )));
    assert_eq!(result, expected);
}

#[test]
fn test_from_ihex_err_address_too_high() {
    let result = from_ihex(
        ":100010000200660227BD010A32646402CB9053DA03\n:00000001FF",
        16,
    );
    let expected = Err(ConversionError::Unpacking(UnpackingError::AddressTooHigh {
        addr: 0x20,
        size: 0x10,
    }));
    assert_eq!(result, expected);
}

#[test]
fn test_from_ihex_extended_linear_address() {
    // Base 0x0001 followed by 16 data bytes at offset 0x0000 -> address
    // 0x10000.
    let result = from_ihex(
        ":020000040001F9\n:10000000000102030405060708090A0B0C0D0E0F78\n:00000001FF",
        0x10010,
    )
    .unwrap();
    assert_eq!(result.len(), 0x10010);
    assert!(result[..0x10000].iter().all(|&b| b == 0));
    assert_eq!(
        &result[0x10000..],
        &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]
    );
}

#[test]
fn test_to_ihex_round_trip_above_64k() {
    // 70 KiB crosses the 64 KiB boundary, so the output must contain an
    // Extended Linear Address record re-basing the second half.
    let data: Vec<u8> = (0..70 * 1024).map(|i| (i % 251) as u8).collect();
    let hex = to_ihex(data.clone()).unwrap();
    assert!(hex.contains(":020000040001"));

    let parsed = from_ihex(&hex, data.len()).unwrap();
    assert_eq!(parsed, data);
}

#[test]
fn test_to_ihex_empty() {
    let hex = to_ihex(vec![]).unwrap();
    assert_eq!(hex.trim(), ":00000001FF");
}

#[test]
fn test_to_ihex_exactly_64k_needs_no_ela_record() {
    let data = vec![0xAB; 64 * 1024];
    let hex = to_ihex(data.clone()).unwrap();
    // Offsets fit in 16 bits up to the last byte at 0xFFFF0, so base 0
    // stays in effect and no type-04 record is emitted.
    assert!(!hex.contains(":02000004"));
    assert_eq!(from_ihex(&hex, data.len()).unwrap(), data);
}

#[test]
fn test_to_ihex_rebases_at_every_64k_boundary() {
    let data: Vec<u8> = (0..130 * 1024).map(|i| (i % 251) as u8).collect();
    let hex = to_ihex(data.clone()).unwrap();
    assert!(hex.contains(":020000040001"));
    assert!(hex.contains(":020000040002"));
    assert_eq!(from_ihex(&hex, data.len()).unwrap(), data);
}

#[test]
fn test_from_ihex_holes_are_zero_filled() {
    // Records at 0x0000 and 0x0020 leave a 16-byte hole that must read
    // back as zeros.
    let result = from_ihex(
        ":100000000200660227BD010A32646402CB9053DA13\n:10002000101112131415161718191A1B1C1D1E1F58\n:00000001FF",
        48,
    )
    .unwrap();
    assert_eq!(result.len(), 48);
    assert_eq!(
        &result[..16],
        &[2, 0, 102, 2, 39, 189, 1, 10, 50, 100, 100, 2, 203, 144, 83, 218]
    );
    assert!(result[16..32].iter().all(|&b| b == 0));
    assert_eq!(
        &result[32..],
        &[
            0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D,
            0x1E, 0x1F
        ]
    );
}

#[test]
fn test_from_ihex_ela_address_too_high() {
    let result = from_ihex(
        ":020000040001F9\n:10000000000102030405060708090A0B0C0D0E0F78\n:00000001FF",
        16,
    );
    assert_eq!(
        result,
        Err(ConversionError::Unpacking(UnpackingError::AddressTooHigh {
            addr: 0x10010,
            size: 16
        }))
    );
}

#[test]
fn test_from_ihex_rejects_extended_segment_address() {
    // Record type 02 is the extended segment address; 8086 real-mode
    // segmentation has no meaning for flat AVR memory.
    let result = from_ihex(":020000020000FC\n:00000001FF", 16);
    assert!(matches!(
        result,
        Err(ConversionError::Unpacking(
            UnpackingError::UnsupportedRecordType(_)
        ))
    ));
}
