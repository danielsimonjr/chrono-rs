"""Exercise the C ABI of our own trusted packaged FMU against Chrono spindle data."""
import csv
import ctypes as c
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree
from zipfile import ZipFile

if not __debug__:
    sys.exit("Run with assertions enabled")

fixture = Path(__file__).resolve().parents[1] / "tests/fmi-drive.csv"
handle, real, integer, ref = c.c_void_p, c.c_double, c.c_int, c.c_uint32
string = c.c_char_p

with ZipFile(sys.argv[1]) as archive, TemporaryDirectory() as tmp:
    root = ElementTree.fromstring(archive.read("modelDescription.xml"))
    assert root.attrib["fmiVersion"] == "2.0"
    assert root.find("CoSimulation").attrib["modelIdentifier"] == "chrono_drive"
    variables = {v.attrib["name"]: int(v.attrib["valueReference"]) for v in root.find("ModelVariables")}
    path = archive.extract("binaries/linux64/chrono_drive.so", tmp)
    lib = c.CDLL(path)

    def bind(name, result, *args):
        fn = getattr(lib, "fmi2" + name)
        fn.argtypes = args
        fn.restype = result
        return fn

    assert bind("GetVersion", string)() == b"2.0"
    assert bind("GetTypesPlatform", string)() == b"default"
    create = bind("Instantiate", handle, string, integer, string, string, handle, integer, integer)
    setup = bind("SetupExperiment", integer, handle, integer, real, real, integer, real)
    enter = bind("EnterInitializationMode", integer, handle)
    exit_init = bind("ExitInitializationMode", integer, handle)
    set_real, get_real = [bind(fn, integer, handle, c.POINTER(ref), c.c_size_t, c.POINTER(real))
                          for fn in ("SetReal", "GetReal")]
    step = bind("DoStep", integer, handle, real, real, integer)
    terminate = bind("Terminate", integer, handle)
    reset = bind("Reset", integer, handle)
    free = bind("FreeInstance", None, handle)
    wheels = ["FL", "FR", "RL", "RR"]
    inputs = (ref * 5)(variables["driveshaft_torque"], *(variables[f"wheel_{w}.moment.y"] for w in wheels))
    outputs = (ref * 5)(variables["driveshaft_speed"], *(variables[f"wheel_{w}.ang_vel.y"] for w in wheels))
    guid = root.attrib["guid"].encode()
    uri = (Path(tmp) / "resources").as_uri().encode()
    assert not create(b"wrong", 0, guid, uri, None, 0, 0)
    assert not create(b"wrong", 1, b"bad-guid", uri, None, 0, 0)
    drive = create(b"drive", 1, guid, uri, None, 0, 0)
    assert drive
    try:
        assert setup(drive, 0, 0, 0, 1, 0.064) == 0
        assert enter(drive) == 0
        assert set_real(drive, ref(variables["step_size"]), 1, real(0.001)) == 0
        assert exit_init(drive) == 0
        largest = 0
        with fixture.open() as src:
            rows = list(csv.reader(src, quoting=csv.QUOTE_NONNUMERIC))
        assert len(rows) == 64
        for i, row in enumerate(rows):
            assert set_real(drive, inputs, 5, (real * 5)(*row[1:6])) == 0
            assert step(drive, i * 0.001, 0.001, 1) == 0
            result = (real * 5)()
            assert get_real(drive, outputs, 5, result) == 0
            for value, expected in zip(result, row[6:]):
                assert abs(value - expected) < 1e-8, (i, value, expected)
                largest = max(largest, abs(value - expected))
        assert terminate(drive) == 0
        assert reset(drive) == 0
        assert get_real(drive, outputs, 5, result) == 0
        assert list(result) == [0] * 5
        print(f"64 communication points, maximum speed error {largest:.3g} rad/s")
    finally:
        free(drive)
