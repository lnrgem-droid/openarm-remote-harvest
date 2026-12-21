#!/usr/bin/env python3
"""Laptop entry point for one observed OpenArm trial."""
import tkinter as tk

from console import Console


if __name__ == "__main__":
    window = tk.Tk()
    Console(window, simple=True)
    window.mainloop()
