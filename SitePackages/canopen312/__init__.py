from SitePackages.canopen312.network import Network, NodeScanner
from SitePackages.canopen312.node import RemoteNode, LocalNode
from SitePackages.canopen312.sdo import SdoCommunicationError, SdoAbortedError
from SitePackages.canopen312.objectdictionary import import_od, export_od, ObjectDictionary, ObjectDictionaryError
from SitePackages.canopen312.profiles.p402 import BaseNode402
try:
    from SitePackages.canopen312._version import version as __version__
except ImportError:
    # package is not installed
    __version__ = "unknown"

Node = RemoteNode

__pypi_url__ = "https://pypi.org/project/canopen/"
