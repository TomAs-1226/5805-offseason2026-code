"""Native alpha7 Driver Station topics, with alpha6 fallback only when absent."""
PRIMARY = "/DriverStation/"
LEGACY = "/FMSInfo/"


def driver_station_value(read, key):
    primary = read(PRIMARY + key)
    return read(LEGACY + key) if primary is None else primary


def valid_control_word(raw):
    return isinstance(raw, (bytes, bytearray)) and len(raw) == 8
