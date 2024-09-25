# coding: utf-8

"""
Interfaces contain low level implementations that interact with CAN hardware.
"""

import warnings
from pkg_resources import iter_entry_points


# interface_name => (module, classname)
BACKENDS = {
    'kvaser':           ('SitePackages.can.interfaces.kvaser',           'KvaserBus'),
    'socketcan':        ('SitePackages.can.interfaces.socketcan',        'SocketcanBus'),
    'serial':           ('SitePackages.can.interfaces.serial.serial_can','SerialBus'),
    'pcan':             ('SitePackages.can.interfaces.pcan',             'PcanBus'),
    'usb2can':          ('SitePackages.can.interfaces.usb2can',          'Usb2canBus'),
    'ixxat':            ('SitePackages.can.interfaces.ixxat',            'IXXATBus'),
    'nican':            ('SitePackages.can.interfaces.nican',            'NicanBus'),
    'iscan':            ('SitePackages.can.interfaces.iscan',            'IscanBus'),
    'virtual':          ('SitePackages.can.interfaces.virtual',          'VirtualBus'),
    'neovi':            ('SitePackages.can.interfaces.ics_neovi',        'NeoViBus'),
    'vector':           ('SitePackages.can.interfaces.vector',           'VectorBus'),
    'slcan':            ('SitePackages.can.interfaces.slcan',            'slcanBus'),
    'canalystii':       ('SitePackages.can.interfaces.canalystii',       'CANalystIIBus'),
    'systec':           ('SitePackages.can.interfaces.systec',           'UcanBus')
}

BACKENDS.update({
    interface.name: (interface.module_name, interface.attrs[0])
    for interface in iter_entry_points('can.interface')
})

# Old entry point name. May be removed >3.0.
for interface in iter_entry_points('python_can.interface'):
    BACKENDS[interface.name] = (interface.module_name, interface.attrs[0])
    warnings.warn('{} is using the deprecated python_can.interface entry point. '.format(interface.name) +
                  'Please change to can.interface instead.', DeprecationWarning)

VALID_INTERFACES = frozenset(list(BACKENDS.keys()) + ['socketcan_native', 'socketcan_ctypes'])
