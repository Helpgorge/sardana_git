#!/usr/bin/env python3
"""Wait for exported devices; disconnected hardware may remain OFF/FAULT."""
import argparse
import time
import tango

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('device')
parser.add_argument('--pool',action='store_true')
parser.add_argument('--timeout',type=float,default=90)
args=parser.parse_args()
deadline=time.monotonic()+args.timeout
last=None
while time.monotonic()<deadline:
    try:
        proxy=tango.DeviceProxy(args.device);proxy.set_timeout_millis(2000);proxy.ping()
        if proxy.state()!=tango.DevState.ON:
            raise RuntimeError(proxy.status())
        if args.pool:
            db=tango.Database();server=db.get_device_info(args.device).ds_full_name
            pairs=list(db.get_device_class_list(server).value_string)
            for name,klass in zip(pairs[::2],pairs[1::2]):
                if klass=='DServer':continue
                item=tango.DeviceProxy(name);item.set_timeout_millis(2000);item.ping()
                # Motor.state() can block on serial I/O even when Pool is ready.
                if klass == 'Controller' and item.state()!=tango.DevState.ON:
                    raise RuntimeError(name+': '+item.status())
        print(args.device+': ready',flush=True)
        break
    except (tango.DevFailed,RuntimeError) as exc:
        last=exc
        time.sleep(.5)
else:
    raise SystemExit(f'Timeout waiting for {args.device}: {last}')
