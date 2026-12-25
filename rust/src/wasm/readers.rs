//! The readers of ChUtilsJSON and ChUtilsYAML for JavaScript: one call, one record, no state.
use super::geometry::INPUT;
use crate::{
    chrono_io::reader_record::{read_json, read_yaml},
    json::Value,
};

/// The input buffer holds the options, of `size` bytes, and the document behind them. The options are a
/// JSON object with the C++ name in `function` and the options of [read_json] or [read_yaml]. Replaces
/// the buffer by the record `{"value": ...}` or `{"error": TEXT}` and returns its length, or 0 for a
/// buffer that is not such a text.
#[no_mangle]
pub extern "C" fn chrono_io_read(size: usize, yaml: bool) -> usize {
    let bytes = INPUT.take();
    let result = (|| {
        let (options, document) = bytes.split_at_checked(size)?;
        let options = Value::parse(std::str::from_utf8(options).ok()?)?;
        let document = std::str::from_utf8(document).ok()?;
        let name = options.get("function")?.as_str()?;
        Some(if yaml {
            read_yaml(name, &options, document)
        } else {
            read_json(name, &options, document).ok_or_else(|| "invalid JSON value".to_owned())
        })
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
