//! The readers of ChUtilsJSON and ChUtilsYAML and the files of ChCheckpointASCII for JavaScript: one call, one record, no
//! state.
use super::geometry::INPUT;
use crate::{
    chrono_io::{
        checkpoint_record,
        json_reader::MAX_BYTES,
        reader_record::{read_json, read_yaml},
    },
    json::Value,
};

/// Replace the input buffer, options of `size` bytes of at most `limit` and a text, by the record `{"value": ...}` or
/// `{"error": TEXT}` that `call` makes. Returns its length, or 0 for a buffer that is not such a text.
fn exchange(
    size: usize,
    limit: usize,
    call: impl FnOnce(&Value, &str) -> Option<Result<Value, String>>,
) -> usize {
    let bytes = INPUT.take();
    let result = (|| {
        let (options, document) = bytes.split_at_checked(size).filter(|_| size <= limit)?;
        let options = Value::parse(std::str::from_utf8(options).ok()?)?;
        call(&options, std::str::from_utf8(document).ok()?)
    })();
    drop(bytes);
    let Some(result) = result else {
        return 0;
    };
    let record = match result {
        Ok(value) => Value::object(vec![("value", value)]),
        Err(message) => Value::object(vec![("error", Value::Str(message))]),
    };
    let text = record.to_text().into_bytes();
    drop(record);
    let n = text.len();
    INPUT.set(text);
    n
}

/// The input buffer holds the options, of `size` bytes and at most 1 MiB, and the document behind them. The options are a
/// JSON object with the C++ name in `function` and the options of [read_json] or [read_yaml].
#[no_mangle]
pub extern "C" fn chrono_io_read(size: usize, yaml: bool) -> usize {
    exchange(size, MAX_BYTES, |options, document| {
        let name = options.get("function")?.as_str()?;
        Some(if yaml {
            read_yaml(name, options, document)
        } else {
            read_json(name, options, document).ok_or_else(|| "invalid JSON value".to_owned())
        })
    })
}

/// The input buffer holds the options of [checkpoint_record::call], of `size` bytes, and the lines of a file behind them.
#[no_mangle]
pub extern "C" fn chrono_io_checkpoint(size: usize) -> usize {
    exchange(size, checkpoint_record::MAX_OPTIONS, |options, text| {
        Some(checkpoint_record::call(options, text)?.map_err(|e| e.to_string()))
    })
}
