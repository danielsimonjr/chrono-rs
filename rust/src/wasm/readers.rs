//! The readers of ChUtilsJSON and ChUtilsYAML and the files of ChCheckpointASCII for JavaScript: one call, one record, no
//! state. The last two exports are ChCheckpointASCII with the world.
use super::{geometry::INPUT, WORLD};
use crate::{
    chrono_io::{
        checkpoint_record,
        json_reader::MAX_BYTES,
        reader_record::{read_json, read_yaml},
    },
    json::Value,
    physics::System,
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
    result.map_or(0, publish)
}

/// Write the record of `result` to the input buffer and return its length.
fn publish(result: Result<Value, String>) -> usize {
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

/// The largest number of bodies, joints, springs and torsion links of [system_save_checkpoint] and
/// [system_load_checkpoint], and the largest text of the latter in bytes.
const MAX_SYSTEM_ITEMS: usize = 8192;
const MAX_SYSTEM_TEXT: usize = 16 << 20;

fn system_size(world: &System) -> Result<(), String> {
    let links = world.joints.len() + world.spring_count() + world.torsion_count();
    if world.bodies().len() + links > MAX_SYSTEM_ITEMS {
        return Err(format!("More than {MAX_SYSTEM_ITEMS} bodies and links"));
    }
    Ok(())
}

/// `ChCheckpoint::Save(ChSystem*)` of the world: the record with the text of [System::save_checkpoint].
#[no_mangle]
pub extern "C" fn system_save_checkpoint() -> usize {
    let text = WORLD.with_borrow(|world| {
        system_size(world)?;
        world.save_checkpoint().map_err(|e| e.to_string())
    });
    drop(INPUT.take());
    publish(text.map(Value::Str))
}

/// `ChCheckpoint::Load(ChSystem*)` of the world with the text in the input buffer ([System::load_checkpoint]): a
/// record with a null value or an error, or 0 for a buffer that is no such text. Both leave the world as it is.
#[no_mangle]
pub extern "C" fn system_load_checkpoint() -> usize {
    let bytes = INPUT.take();
    let Some(text) = std::str::from_utf8(&bytes)
        .ok()
        .filter(|t| t.len() <= MAX_SYSTEM_TEXT)
    else {
        return 0;
    };
    let result = WORLD.with_borrow_mut(|world| {
        system_size(world)?;
        world.load_checkpoint(text).map_err(|e| e.to_string())
    });
    drop(bytes);
    publish(result.map(|()| Value::Null))
}
