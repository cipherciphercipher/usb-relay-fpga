// pollrate.c  -  how many reports a second each mouse really delivers.
//
// Windows hands every mouse report to a program that asks for raw input, one WM_INPUT
// per report, but only at the full rate while that program's window is in front.  This
// tool counts those reports per mouse, so a mouse plugged straight into the PC and the
// same mouse behind the relay can be compared.  Move the mouse while the window is in
// front; a mouse at rest sends nothing.
//
// Build (no dependencies beyond the Windows SDK headers a C compiler ships with):
//     zig cc -O2 -municode -o pollrate.exe pollrate.c -luser32 -lgdi32 -Wl,--subsystem,windows
// Keys: R clears the peaks, Esc closes.
//
// Record mode:  pollrate.exe --capture <seconds> <file.csv>
// writes every report received in that time to the file (microseconds since the start,
// which mouse, x and y movement, button flags, whether the window was in front) and then
// closes.  It is for comparing what the PC receives in different situations.

#define WIN32_LEAN_AND_MEAN
#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <wchar.h>

#define MAX_DEV   8
#define BUCKETS   4                 // four quarter-seconds make the rate shown
#define TICK_MS   250

typedef struct {
    HANDLE   h;
    wchar_t  name[48];
    unsigned bucket[BUCKETS];       // reports in each of the last quarter-seconds
    unsigned cur;                   // reports in the quarter-second now running
    unsigned rate, peak;            // reports in the last second; the highest seen
    LONGLONG last;                  // time of the last report, in counter ticks
    double   gap_now_us;            // longest gap between two reports, this quarter
    double   gap_q[BUCKETS];
    double   gap_us;                // longest gap in the last second, while moving
    unsigned long long total;
} Dev;

typedef struct { LONGLONG t; short dx, dy; unsigned short btn; unsigned char dev, fg; } Ev;
#define MAX_EV 400000
static Ev      *ev;                 // record mode: every report
static unsigned nev;
static LONGLONG cap_t0, cap_ticks;  // record mode: start, and how long, in counter ticks
static wchar_t  cap_path[MAX_PATH];
static HWND     g_wnd;

static Dev      dev[MAX_DEV];
static int      ndev;
static LONGLONG qpf;
static HFONT    f_big, f_small, f_mid;

static const COLORREF C_BG = RGB(0x1c, 0x1d, 0x22), C_PANEL = RGB(0x27, 0x28, 0x2f),
                      C_TEXT = RGB(0xdc, 0xdd, 0xe3), C_DIM = RGB(0x8b, 0x8d, 0x98),
                      C_ACC = RGB(0x94, 0xa0, 0xff), C_WARN = RGB(0xff, 0xb4, 0x6b);

static void name_of(HANDLE h, wchar_t *out, int n)
{
    wchar_t path[512];
    UINT len = 511;
    out[0] = 0;
    if (GetRawInputDeviceInfoW(h, RIDI_DEVICENAME, path, &len) != (UINT)-1) {
        path[511] = 0;
        const wchar_t *v = wcsstr(path, L"VID_"), *p = wcsstr(path, L"PID_");
        if (v && p) { swprintf(out, n, L"VID %.4ls  PID %.4ls", v + 4, p + 4); return; }
    }
    swprintf(out, n, L"mouse %p", (void *)h);
}

static Dev *slot(HANDLE h)
{
    for (int i = 0; i < ndev; i++)
        if (dev[i].h == h) return &dev[i];
    if (ndev == MAX_DEV) return NULL;
    Dev *d = &dev[ndev++];
    ZeroMemory(d, sizeof *d);
    d->h = h;
    name_of(h, d->name, 48);
    return d;
}

static void on_input(HRAWINPUT hri)
{
    RAWINPUT ri;
    UINT size = sizeof ri;
    if (GetRawInputData(hri, RID_INPUT, &ri, &size, sizeof(RAWINPUTHEADER)) == (UINT)-1) return;
    if (ri.header.dwType != RIM_TYPEMOUSE || !ri.header.hDevice) return;
    Dev *d = slot(ri.header.hDevice);
    if (!d) return;
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    if (d->last) {
        double us = (double)(now.QuadPart - d->last) * 1e6 / (double)qpf;
        // a pause of 50 ms or more is the hand stopping, not a lost report
        if (us < 50000.0 && us > d->gap_now_us) d->gap_now_us = us;
    }
    d->last = now.QuadPart;
    d->cur++;
    d->total++;
    if (ev && nev < MAX_EV && now.QuadPart - cap_t0 <= cap_ticks) {
        Ev *e = &ev[nev++];
        e->t = now.QuadPart - cap_t0;
        e->dx = (short)ri.data.mouse.lLastX;
        e->dy = (short)ri.data.mouse.lLastY;
        e->btn = ri.data.mouse.usButtonFlags;
        e->dev = (unsigned char)(d - dev);
        e->fg = GetForegroundWindow() == g_wnd;
    }
}

static void save_capture(void)
{
    FILE *f = _wfopen(cap_path, L"w");
    if (!f) return;
    for (int i = 0; i < ndev; i++) fwprintf(f, L"# mouse %d: %ls\n", i, dev[i].name);
    fwprintf(f, L"t_us,mouse,dx,dy,buttons,front\n");
    for (unsigned i = 0; i < nev; i++)
        fwprintf(f, L"%.1f,%u,%d,%d,%u,%u\n", (double)ev[i].t * 1e6 / (double)qpf,
                 ev[i].dev, ev[i].dx, ev[i].dy, ev[i].btn, ev[i].fg);
    fclose(f);
}

static void tick(void)
{
    for (int i = 0; i < ndev; i++) {
        Dev *d = &dev[i];
        for (int b = BUCKETS - 1; b > 0; b--) { d->bucket[b] = d->bucket[b - 1]; d->gap_q[b] = d->gap_q[b - 1]; }
        d->bucket[0] = d->cur;  d->gap_q[0] = d->gap_now_us;
        d->cur = 0;             d->gap_now_us = 0;
        d->rate = 0;            d->gap_us = 0;
        for (int b = 0; b < BUCKETS; b++) {
            d->rate += d->bucket[b];
            if (d->gap_q[b] > d->gap_us) d->gap_us = d->gap_q[b];
        }
        if (d->rate > d->peak) d->peak = d->rate;
    }
}

static const wchar_t *grade(unsigned hz)
{
    return hz >= 7000 ? L"8K" : hz >= 3500 ? L"4K" : hz >= 1750 ? L"2K" :
           hz >= 850 ? L"1K" : hz >= 425 ? L"500" : hz >= 100 ? L"125-250" : L"";
}

static void text(HDC dc, HFONT f, COLORREF c, int x, int y, const wchar_t *s)
{
    SelectObject(dc, f);
    SetTextColor(dc, c);
    TextOutW(dc, x, y, s, (int)wcslen(s));
}

static void paint(HWND w)
{
    PAINTSTRUCT ps;
    HDC wdc = BeginPaint(w, &ps);
    RECT rc;
    GetClientRect(w, &rc);
    HDC dc = CreateCompatibleDC(wdc);
    HBITMAP bm = CreateCompatibleBitmap(wdc, rc.right, rc.bottom);
    HGDIOBJ old = SelectObject(dc, bm);
    HBRUSH bg = CreateSolidBrush(C_BG), panel = CreateSolidBrush(C_PANEL);
    FillRect(dc, &rc, bg);
    SetBkMode(dc, TRANSPARENT);

    text(dc, f_mid, ev ? C_WARN : C_TEXT, 20, 14, ev ? L"Mouse polling rate  -  RECORDING" : L"Mouse polling rate");
    text(dc, f_small, GetForegroundWindow() == w ? C_DIM : C_WARN, 20, 42,
         GetForegroundWindow() == w ? L"Move a mouse.  Keep this window in front: Windows slows the count otherwise."
                                    : L"This window is not in front: the numbers below are not valid right now.");
    if (!ndev) text(dc, f_small, C_DIM, 20, 86, L"No mouse reports yet.");

    wchar_t s[96];
    for (int i = 0; i < ndev; i++) {
        Dev *d = &dev[i];
        RECT r = { 14, 76 + i * 92, rc.right - 14, 76 + i * 92 + 82 };
        FillRect(dc, &r, panel);
        text(dc, f_small, C_DIM, r.left + 14, r.top + 8, d->name);
        swprintf(s, 96, L"%u", d->rate);
        text(dc, f_big, d->rate ? C_ACC : C_DIM, r.left + 14, r.top + 26, s);
        SIZE sz;
        SelectObject(dc, f_big);
        GetTextExtentPoint32W(dc, s, (int)wcslen(s), &sz);
        text(dc, f_mid, C_DIM, r.left + 20 + sz.cx, r.top + 44, L"reports / s");
        text(dc, f_mid, C_TEXT, r.left + 150 + sz.cx, r.top + 44, grade(d->rate));
        swprintf(s, 96, L"peak %u", d->peak);
        text(dc, f_small, C_TEXT, r.right - 210, r.top + 16, s);
        if (d->gap_us > 0) swprintf(s, 96, L"longest gap %.2f ms", d->gap_us / 1000.0);
        else               swprintf(s, 96, L"longest gap -");
        text(dc, f_small, C_TEXT, r.right - 210, r.top + 38, s);
        swprintf(s, 96, L"%llu reports in all", d->total);
        text(dc, f_small, C_DIM, r.right - 210, r.top + 58, s);
    }
    text(dc, f_small, C_DIM, 20, rc.bottom - 26, L"R clears the peaks    Esc closes");

    BitBlt(wdc, 0, 0, rc.right, rc.bottom, dc, 0, 0, SRCCOPY);
    SelectObject(dc, old);
    DeleteObject(bm); DeleteObject(bg); DeleteObject(panel); DeleteDC(dc);
    EndPaint(w, &ps);
}

static LRESULT CALLBACK proc(HWND w, UINT m, WPARAM wp, LPARAM lp)
{
    switch (m) {
    case WM_INPUT:
        on_input((HRAWINPUT)lp);
        return DefWindowProcW(w, m, wp, lp);
    case WM_TIMER:
        tick();
        InvalidateRect(w, NULL, FALSE);
        if (ev) {
            LARGE_INTEGER now;
            QueryPerformanceCounter(&now);
            if (now.QuadPart - cap_t0 > cap_ticks) { save_capture(); DestroyWindow(w); }
        }
        return 0;
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) DestroyWindow(w);
        if (wp == 'R')
            for (int i = 0; i < ndev; i++) { dev[i].peak = 0; dev[i].total = 0; }
        return 0;
    case WM_ACTIVATE:
        InvalidateRect(w, NULL, FALSE);
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT:
        paint(w);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(w, m, wp, lp);
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE prev, PWSTR cmd, int show)
{
    (void)prev;
    LARGE_INTEGER f;
    QueryPerformanceFrequency(&f);
    qpf = f.QuadPart;

    double secs = 0;
    if (cmd && swscanf(cmd, L" --capture %lf %259ls", &secs, cap_path) == 2 && secs > 0) {
        // a path given in quotes: take the quotes off
        size_t n = wcslen(cap_path);
        if (n >= 2 && cap_path[0] == L'"') {
            if (cap_path[n - 1] == L'"') cap_path[n - 1] = 0;
            memmove(cap_path, cap_path + 1, (wcslen(cap_path + 1) + 1) * sizeof(wchar_t));
        }
        ev = (Ev *)HeapAlloc(GetProcessHeap(), 0, sizeof(Ev) * MAX_EV);
        cap_ticks = (LONGLONG)(secs * (double)qpf);
    }

    WNDCLASSW wc = { 0 };
    wc.lpfnWndProc = proc;
    wc.hInstance = inst;
    wc.hCursor = LoadCursorW(NULL, IDC_ARROW);
    wc.lpszClassName = L"pollrate";
    RegisterClassW(&wc);

    f_big   = CreateFontW(-40, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    f_mid   = CreateFontW(-19, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    f_small = CreateFontW(-14, 0, 0, 0, FW_NORMAL,   0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");

    HWND w = CreateWindowExW(0, L"pollrate", L"Mouse polling rate",
                             WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX,
                             CW_USEDEFAULT, CW_USEDEFAULT, 640, 480, NULL, NULL, inst, NULL);
    if (!w) return 1;
    g_wnd = w;

    // every mouse, and only while this window is in front (no RIDEV_INPUTSINK): Windows
    // thins raw input out for windows in the background, which would give a false low rate
    RAWINPUTDEVICE rid = { 0x01, 0x02, 0, w };
    if (!RegisterRawInputDevices(&rid, 1, sizeof rid)) return 2;

    SetTimer(w, 1, TICK_MS, NULL);
    ShowWindow(w, show);
    SetForegroundWindow(w);
    if (ev) { LARGE_INTEGER t0; QueryPerformanceCounter(&t0); cap_t0 = t0.QuadPart; }
    MSG msg;
    while (GetMessageW(&msg, NULL, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return 0;
}
