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

handle, real, integer, ref = c.c_void_p, c.c_double, c.c_int, c.c_uint32
string = c.c_char_p

with ZipFile(sys.argv[1]) as archive, TemporaryDirectory() as tmp:
    root = ElementTree.fromstring(archive.read("modelDescription.xml"))
    assert root.attrib["fmiVersion"] == "2.0"
    identifier = root.find("CoSimulation").attrib["modelIdentifier"]
    assert identifier in ("chrono_drive", "chrono_vehicle_rig")
    mobile = identifier == "chrono_vehicle_rig"
    table = "fmi-vehicle.csv" if mobile else "fmi-drive.csv"
    fixture = Path(__file__).resolve().parents[1] / "tests" / table
    nodes = root.find("ModelVariables")
    variables = {v.attrib["name"]: int(v.attrib["valueReference"]) for v in nodes}
    path = archive.extract(f"binaries/linux64/{identifier}.so", tmp)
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
    def references(role):
        ids = [variables[v.attrib["name"]] for v in nodes if v.attrib["causality"] == role]
        return (ref * len(ids))(*ids)

    inputs, outputs = references("input"), references("output")
    ni, no = len(inputs), len(outputs)
    assert (ni, no) == ((38, 67) if mobile else (5, 5))
    assert inputs[0] == variables["driveshaft_torque"]
    assert outputs[0] == variables["driveshaft_speed"]
    if mobile:
        assert inputs[1] == variables["steering"] and outputs[1] == variables["ref_frame.pos.x"]
    else:
        for i, w in enumerate(["FL", "FR", "RL", "RR"], 1):
            assert inputs[i] == variables[f"wheel_{w}.moment.y"]
            assert outputs[i] == variables[f"wheel_{w}.ang_vel.y"]
    expected_initial = [float(v.find("Real").attrib["start"]) for v in nodes if v.attrib["causality"] == "output"]
    guid = root.attrib["guid"].encode()
    uri = (Path(tmp) / "resources").as_uri().encode()
    assert not create(b"wrong", 0, guid, uri, None, 0, 0)
    assert not create(b"wrong", 1, b"bad-guid", uri, None, 0, 0)
    drive = create(b"drive", 1, guid, uri, None, 0, 0)
    assert drive
    try:
        assert setup(drive, 0, 0, 0, 1, 0.088 if mobile else 0.064) == 0
        assert enter(drive) == 0
        assert set_real(drive, ref(variables["step_size"]), 1, real(0.001)) == 0
        assert exit_init(drive) == 0
        largest = 0
        with fixture.open() as src:
            rows = list(csv.reader(src, quoting=csv.QUOTE_NONNUMERIC))
        assert len(rows) == 64
        current = 0.
        for i, row in enumerate(rows):
            assert len(row) == 1 + ni + no
            assert set_real(drive, inputs, ni, (real * ni)(*row[1:1+ni])) == 0
            interval = 0.0025 if mobile and i % 4 == 3 else 0.001
            assert step(drive, current, interval, 1) == 0
            current += interval
            assert abs(current - row[0]) < 1e-14
            result = (real * no)()
            assert get_real(drive, outputs, no, result) == 0
            for value, expected in zip(result, row[1+ni:]):
                assert abs(value - expected) < (1e-10 if mobile else 1e-8), (i, value, expected)
                largest = max(largest, abs(value - expected))
        assert terminate(drive) == 0
        assert reset(drive) == 0
        assert get_real(drive, outputs, no, result) == 0
        assert list(result) == expected_initial
        print(f"64 communication points, {no} outputs, maximum absolute error {largest:.3g}")
    finally:
        free(drive)
