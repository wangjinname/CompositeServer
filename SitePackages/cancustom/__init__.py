from .cancustom import ICANBusMessage, CANBusCustom, MultiCANBusCustom

try:
    from ._version import version as __version__
except ImportError:
    # package is not installed
    __version__ = "unknown"

__pypi_url__ = ""
