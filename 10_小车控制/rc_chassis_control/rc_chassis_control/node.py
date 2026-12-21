"""Compatibility import; CAN0 implementation lives in can0_control.py."""
from .can0_control import RcChassisControl, main

if __name__ == "__main__":
    main()
