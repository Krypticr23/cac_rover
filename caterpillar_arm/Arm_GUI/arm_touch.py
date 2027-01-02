"""Two-finger touch input for the arm GUI. Tkinter only sees ONE pointer, so on Windows this reads WM_TOUCH itself
(ctypes, no extra package). Pure parts first (finger roles), the Windows glue after.

Roles: with two fingers down, the LEFT one places the scoop-link start (the wrist: shoulder and elbow follow by inverse
kinematics) and the RIGHT one turns the scoop. One finger alone places the wrist. A mouse works too: left button places
the wrist, right button aims the scoop.
"""
import sys
import time


class TouchRoles:
    """Keeps which touch id is the 'position' finger and which is the 'angle' finger."""

    def __init__(self):
        self.pos = None
        self.ang = None

    def update(self, touches):
        """touches: {id: (x, y)} of the fingers that are down. Returns (position_xy or None, angle_xy or None)."""
        if self.pos not in touches:
            self.pos = None
        if self.ang not in touches:
            self.ang = None
        new = sorted((i for i in touches if i not in (self.pos, self.ang)), key=lambda i: touches[i][0])
        if self.pos is None and self.ang is None:
            if len(new) >= 2:
                self.pos, self.ang = new[0], new[-1]          # leftmost places the wrist, rightmost aims the scoop
            elif new:
                self.pos = new[0]
        elif self.ang is None and new:
            self.ang = new[-1]
            if touches[self.ang][0] < touches[self.pos][0]:   # the second finger landed to the left: swap the roles
                self.pos, self.ang = self.ang, self.pos
        elif self.pos is None and new:
            self.pos = new[0]
        return (touches[self.pos] if self.pos is not None else None,
                touches[self.ang] if self.ang is not None else None)


class WinTouch:
    """Receives WM_TOUCH for one Tk widget (Windows 7+). `callback({id: (x, y)})` gets the fingers that are down, in the
    widget's own pixel coordinates, after every touch message. Does nothing (available = False) elsewhere."""
    WM_TOUCH, GWLP_WNDPROC = 0x0240, -4
    DOWN, MOVE, UP = 0x0002, 0x0001, 0x0004

    def __init__(self, widget, callback):
        self.widget, self.callback = widget, callback
        self.active = {}
        self.last_event = 0.0
        self.available = False
        self._old = None
        self._proc = None
        if not sys.platform.startswith('win'):
            return
        import ctypes
        from ctypes import wintypes
        self.ct, self.wt = ctypes, wintypes

        class TOUCHINPUT(ctypes.Structure):
            _fields_ = [('x', wintypes.LONG), ('y', wintypes.LONG), ('hSource', wintypes.HANDLE),
                        ('dwID', wintypes.DWORD), ('dwFlags', wintypes.DWORD), ('dwMask', wintypes.DWORD),
                        ('dwTime', wintypes.DWORD), ('dwExtraInfo', ctypes.c_size_t),
                        ('cxContact', wintypes.DWORD), ('cyContact', wintypes.DWORD)]
        self.TOUCHINPUT = TOUCHINPUT
        u = ctypes.windll.user32
        self.u = u
        LRESULT, HWND, UINT = ctypes.c_ssize_t, ctypes.c_void_p, ctypes.c_uint
        WPARAM, LPARAM = ctypes.c_size_t, ctypes.c_ssize_t
        self._WNDPROC = ctypes.WINFUNCTYPE(LRESULT, HWND, UINT, WPARAM, LPARAM)
        setlong = getattr(u, 'SetWindowLongPtrW', None) or u.SetWindowLongW
        setlong.restype, setlong.argtypes = ctypes.c_void_p, [HWND, ctypes.c_int, ctypes.c_void_p]
        u.CallWindowProcW.restype = LRESULT
        u.CallWindowProcW.argtypes = [ctypes.c_void_p, HWND, UINT, WPARAM, LPARAM]
        u.GetTouchInputInfo.argtypes = [ctypes.c_void_p, UINT, ctypes.POINTER(TOUCHINPUT), ctypes.c_int]
        u.CloseTouchInputHandle.argtypes = [ctypes.c_void_p]
        u.RegisterTouchWindow.argtypes = [HWND, wintypes.ULONG]
        self._setlong = setlong
        self.hwnd = widget.winfo_id()
        self._proc = self._WNDPROC(self._wndproc)
        self._old = setlong(self.hwnd, self.GWLP_WNDPROC, ctypes.cast(self._proc, ctypes.c_void_p))
        self.available = bool(u.RegisterTouchWindow(self.hwnd, 0))

    def detach(self):
        if self._old and self.available:
            self._setlong(self.hwnd, self.GWLP_WNDPROC, self._old)
            self.u.UnregisterTouchWindow(self.hwnd)
        self.available = False
        self.active.clear()

    def _client_origin_and_size(self):
        """Canvas origin and size in PHYSICAL pixels (the touch coordinates' unit), whatever the DPI awareness of Tk."""
        ct, wt, u = self.ct, self.wt, self.u
        old = None
        try:
            u.SetThreadDpiAwarenessContext.restype = ct.c_void_p
            u.SetThreadDpiAwarenessContext.argtypes = [ct.c_void_p]
            old = u.SetThreadDpiAwarenessContext(ct.c_void_p(-4))      # per-monitor v2
        except AttributeError:
            pass
        pt, rc = wt.POINT(0, 0), wt.RECT()
        u.ClientToScreen(self.hwnd, ct.byref(pt))
        u.GetClientRect(self.hwnd, ct.byref(rc))
        if old:
            u.SetThreadDpiAwarenessContext(ct.c_void_p(old))
        return pt.x, pt.y, max(1, rc.right - rc.left), max(1, rc.bottom - rc.top)

    def _wndproc(self, hwnd, msg, wparam, lparam):
        if msg == self.WM_TOUCH:
            n = wparam & 0xFFFF
            buf = (self.TOUCHINPUT * n)()
            if self.u.GetTouchInputInfo(lparam, n, buf, self.ct.sizeof(self.TOUCHINPUT)):
                ox, oy, pw, ph = self._client_origin_and_size()
                w, h = max(1, self.widget.winfo_width()), max(1, self.widget.winfo_height())
                for t in buf:
                    if t.dwFlags & self.UP:
                        self.active.pop(t.dwID, None)
                    else:
                        self.active[t.dwID] = ((t.x / 100.0 - ox) * w / pw, (t.y / 100.0 - oy) * h / ph)
                self.last_event = time.time()
                try:
                    self.callback(dict(self.active))
                except Exception:           # never let a GUI error escape into the window procedure
                    pass
            self.u.CloseTouchInputHandle(lparam)
            return 0
        return self.u.CallWindowProcW(self._old, hwnd, msg, wparam, lparam)
