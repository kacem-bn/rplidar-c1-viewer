// RPLIDAR C1 live viewer for macOS. Shows real sensor readings only: there is no
// simulated or demo data in this program. Uses the Slamtec SDK in third_party/rplidar_sdk.
#import <Cocoa/Cocoa.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/serial/IOSerialKeys.h>
#include <fcntl.h>
#include <libproc.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"

typedef std::chrono::steady_clock Clock;
static double secondsSince(Clock::time_point t) {
    return std::chrono::duration<double>(Clock::now() - t).count();
}
static const int kBaud = 460800, kVID = 0x10c4, kPID = 0xea60;
static std::string gPort;    // --port, or "" to find the sensor by its USB ID
static int gBaud = kBaud;    // --baud
static const size_t kTrail = 4;  // earlier revolutions drawn faded

struct Sample { float deg, m; };
struct Scan { Clock::time_point t; std::vector<Sample> pts; size_t total = 0; };
enum class State { Idle, Connecting, Scanning, Stopping, Failed };

// ---------------------------------------------------------------- serial port
static long usbNumber(io_object_t s, CFStringRef key) {
    CFTypeRef v = IORegistryEntrySearchCFProperty(s, kIOServicePlane, key, kCFAllocatorDefault,
                                                  kIORegistryIterateRecursively | kIORegistryIterateParents);
    long n = -1;
    if (v) { if (CFGetTypeID(v) == CFNumberGetTypeID()) CFNumberGetValue((CFNumberRef)v, kCFNumberLongType, &n); CFRelease(v); }
    return n;
}

// Serial ports that belong to a CP2102N (VID 10c4, PID ea60). Nothing is opened.
static std::vector<std::string> findPorts() {
    std::vector<std::string> out;
    io_iterator_t it;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching(kIOSerialBSDServiceValue), &it)) return out;
    while (io_object_t s = IOIteratorNext(it)) {
        if (usbNumber(s, CFSTR("idVendor")) == kVID && usbNumber(s, CFSTR("idProduct")) == kPID) {
            CFTypeRef p = IORegistryEntryCreateCFProperty(s, CFSTR(kIOCalloutDeviceKey), kCFAllocatorDefault, 0);
            char b[256];
            if (p && CFStringGetCString((CFStringRef)p, b, sizeof b, kCFStringEncodingUTF8)) out.push_back(b);
            if (p) CFRelease(p);
        }
        IOObjectRelease(s);
    }
    IOObjectRelease(it);
    return out;
}

// Name of another program that has the port open, or "".
static std::string portUser(const std::string &port) {
    std::string tty = port;
    size_t c = tty.find("/cu.");
    if (c != std::string::npos) tty.replace(c, 4, "/tty.");
    for (const std::string &path : {port, tty}) {
        pid_t pids[64];
        int n = proc_listpidspath(PROC_ALL_PIDS, 0, path.c_str(), 0, pids, sizeof pids);
        for (int i = 0; i < n / (int)sizeof(pid_t); i++) {
            if (pids[i] == getpid() || pids[i] == 0) continue;
            char name[256] = "";
            proc_name(pids[i], name, sizeof name);
            return std::string(name[0] ? name : "another program") + " (PID " + std::to_string(pids[i]) + ")";
        }
    }
    return "";
}

// Finds the sensor's port. Returns "" when it is ready to use, otherwise what to tell the user.
// Never opens the port.
static std::string checkPort(std::string &port) {
    std::vector<std::string> ports = findPorts();
    std::string list;
    for (const std::string &p : ports) list += "\n" + p;
    if (!gPort.empty()) {
        struct stat st = {};
        if (stat(gPort.c_str(), &st) != 0 && errno == ENOENT)
            return "Port " + gPort + " was not found.\n" +
                   (ports.empty() ? "No RPLIDAR C1 USB adapter is connected either." : "Ports that could be the sensor:" + list);
        if (!S_ISCHR(st.st_mode)) return gPort + " is not a serial port.";
        port = gPort;
    } else {
        if (ports.empty())
            return "No sensor detected.\nConnect the RPLIDAR C1 to a USB port on this Mac.";
        if (ports.size() > 1)  // 10c4:ea60 is a generic ID, so never guess
            return "More than one matching USB adapter is connected:" + list +
                   "\nStart the viewer with --port and the sensor's port.";
        port = ports[0];
    }
    if (access(port.c_str(), R_OK | W_OK) != 0)
        return errno == ENOENT ? "The sensor is still connecting. Wait a moment."
                               : "This Mac account is not allowed to use " + port + ".\nUnplug the sensor and plug it in again.";
    std::string user = portUser(port);
    if (!user.empty()) return "The sensor is being used by " + user + ".\nClose that program to continue.";
    return "";
}

// Works around a bug in Slamtec SDK 2.1.0. When the SDK closes the port, it frees any received data still in
// its queue with delete[] instead of delete (AsyncTransceiver::unbindAndClose), and the app crashes. This is
// easy to trigger with a device that keeps sending, such as an ESP32 board. The SDK files are kept unchanged,
// so this class passes everything to the SDK's own channel, and drain() lets the queue empty before closing.
class SafeChannel : public sl::ISerialPortChannel {
public:
    explicit SafeChannel(sl::IChannel *c) : ch(static_cast<sl::ISerialPortChannel *>(c)) {}
    ~SafeChannel() { delete ch; }
    void drain() { closing = true; usleep(300000); }  // take no new data, let the SDK use what it has
    bool open() { return ch->open(); }
    void close() { ch->close(); }
    void flush() { ch->flush(); }
    bool waitForData(size_t n, sl_u32 ms, size_t *ready) { return ch->waitForData(n, ms, ready); }
    sl_result waitForDataExt(size_t &n, sl_u32 ms) {
        sl_result r = closing ? SL_RESULT_OPERATION_TIMEOUT : ch->waitForDataExt(n, ms);
        if (!closing) return r;
        n = 0;
        usleep(10000);
        return SL_RESULT_OPERATION_TIMEOUT;
    }
    int write(const void *d, size_t n) { return ch->write(d, n); }
    int read(void *d, size_t n) { return ch->read(d, n); }
    void clearReadCache() { ch->clearReadCache(); }
    void setDTR(bool on) { ch->setDTR(on); }
    int getChannelType() { return ch->getChannelType(); }
private:
    sl::ISerialPortChannel *ch;
    std::atomic<bool> closing{false};
};

// ---------------------------------------------------------------- sensor thread
class Sensor {
public:
    std::mutex mu;                 // guards the fields below
    State state = State::Idle;
    std::string message = "Sensor connected. Press Start to begin scanning.";
    std::string info;
    std::deque<Scan> scans;        // newest last
    std::deque<Clock::time_point> times;
    long revolutions = 0;

    void start() {
        if (busy()) return;
        if (th.joinable()) th.join();
        stopFlag = false;
        { std::lock_guard<std::mutex> l(mu); scans.clear(); times.clear(); info.clear(); revolutions = 0; }
        set(State::Connecting, "Connecting to the sensor...");
        running = true;
        th = std::thread([this] { run(); running = false; });
    }
    void stop() {
        if (!busy()) return;
        stopFlag = true;
        set(State::Stopping, "Stopping...");
    }
    bool busy() const { return running; }
    void clearFailure() {  // the cause of an earlier failure has gone away
        std::lock_guard<std::mutex> l(mu);
        if (state == State::Failed) { state = State::Idle; message = "Sensor connected. Press Start to begin scanning."; }
    }
    void finish() { if (th.joinable()) th.join(); }

private:
    std::thread th;
    std::atomic<bool> stopFlag{false}, running{false};

    void set(State s, const std::string &m) {
        std::lock_guard<std::mutex> l(mu);
        state = s; message = m;
    }

    void run() {
        std::string port, problem = checkPort(port);
        if (!problem.empty()) return set(State::Failed, problem);

        SafeChannel *ch = new SafeChannel(*sl::createSerialPortChannel(port, gBaud));
        sl::ILidarDriver *drv = *sl::createLidarDriver();
        std::string error = session(drv, ch, port);
        if (access(port.c_str(), F_OK) != 0) {
            // Unplugged: the SDK may never return from closing, so do not wait for it.
            std::thread([drv, ch] { ch->drain(); delete drv; delete ch; }).detach();
            return set(State::Failed, "The sensor was unplugged. Reconnect it and press Start.");
        }
        ch->drain();
        delete drv;  // closes the port
        delete ch;
        if (error.empty()) set(State::Idle, "Stopped.");
        else set(State::Failed, error);
    }

    std::string session(sl::ILidarDriver *drv, sl::IChannel *ch, const std::string &port) {
        // connect() reports OK even if the port did not open, so getDeviceInfo is the real test.
        drv->connect(ch);
        int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd >= 0) { ioctl(fd, TIOCEXCL); close(fd); }  // other programs now get "busy"

        sl_lidar_response_device_info_t di;
        sl_result r = drv->getDeviceInfo(di);
        if (SL_IS_FAIL(r) && !stopFlag) r = drv->getDeviceInfo(di);
        if (SL_IS_FAIL(r)) return stopFlag ? "" : noAnswer(port, r);
        std::string model;
        drv->getModelNameDescriptionString(model, true, &di);
        if (drv->getLIDARMajorType(&di) != sl::LIDAR_MAJOR_TYPE_C_SERIES)
            return "Connected device is not an RPLIDAR C series (" + model + ").";
        sl_lidar_response_device_health_t h;
        r = drv->getHealth(h);
        if (SL_IS_FAIL(r)) return "Could not read the sensor's health (" + hex(r) + ").";
        if (h.status == SL_LIDAR_STATUS_ERROR) return "The sensor reports a health error. Scan not started.";
        char b[256];
        snprintf(b, sizeof b, "%s   firmware %d.%02d   health %s   %s   %d baud", model.c_str(),
                 di.firmware_version >> 8, di.firmware_version & 0xff, h.status ? "WARNING" : "OK", port.c_str(), gBaud);
        { std::lock_guard<std::mutex> l(mu); info = b; if (!stopFlag) message = "Motor starting..."; }
        if (stopFlag) return "";

        drv->setMotorSpeed();
        std::string error;
        sl::LidarScanMode mode;
        r = drv->startScan(false, true, 0, &mode);
        if (SL_IS_FAIL(r)) error = "Could not start scanning (" + hex(r) + ").";
        Clock::time_point last = Clock::now();
        bool any = false;
        std::vector<sl_lidar_response_measurement_node_hq_t> buf(8192);
        while (error.empty() && !stopFlag) {
            size_t n = buf.size();
            r = drv->grabScanDataHq(buf.data(), n, 500);
            if (SL_IS_FAIL(r)) {
                // The first revolution can take a few seconds while the motor spins up.
                if (secondsSince(last) > (any ? 2.0 : 8.0) || access(port.c_str(), F_OK) != 0)
                    error = "The sensor stopped sending data. Check the cable and press Start.";
                continue;
            }
            last = Clock::now(); any = true;
            Scan s; s.t = last; s.total = n; s.pts.reserve(n);
            for (size_t i = 0; i < n; i++)
                if (buf[i].dist_mm_q2)  // 0 = no return
                    s.pts.push_back({buf[i].angle_z_q14 * 90.f / 16384.f, buf[i].dist_mm_q2 / 4000.f});
            std::lock_guard<std::mutex> l(mu);
            if (!stopFlag) { state = State::Scanning; message = "Live"; }
            scans.push_back(std::move(s)); revolutions++;
            while (scans.size() > 12) scans.pop_front();
            times.push_back(last);
            while (times.size() > 21) times.pop_front();
        }
        drv->stop();
        drv->setMotorSpeed(0);
        return error;
    }
    static std::string noAnswer(const std::string &port, sl_result r) {
        std::string s = "The device on " + port + " did not answer like an RPLIDAR at " + std::to_string(gBaud) + " baud (" + hex(r) + ").\n";
        if (gBaud != kBaud) return s + "The RPLIDAR C1 uses " + std::to_string(kBaud) + " baud. Start again without --baud.";
        return s + "Check that this is the sensor: other boards, such as many ESP32 boards, use the same USB ID. Then reconnect it and try again.";
    }
    static std::string hex(sl_result r) { char b[16]; snprintf(b, sizeof b, "0x%08x", (unsigned)r); return b; }
};

// ---------------------------------------------------------------- drawing
static NSColor *rgb(double r, double g, double b, double a = 1) { return [NSColor colorWithSRGBRed:r green:g blue:b alpha:a]; }
static NSColor *textColor() { return rgb(0.92, 0.94, 0.96); }
static NSColor *dimColor() { return rgb(0.60, 0.65, 0.71); }
static NSColor *distanceColor(double f, double a) {  // near = orange, far = blue
    f = std::min(1.0, std::max(0.0, f));
    return [NSColor colorWithHue:0.07 + 0.50 * f saturation:0.80 brightness:1.0 alpha:a];
}
static void drawText(NSString *s, NSPoint p, double size, NSColor *c, int align = 0) {
    NSDictionary *a = @{NSFontAttributeName: [NSFont monospacedDigitSystemFontOfSize:size weight:NSFontWeightRegular],
                        NSForegroundColorAttributeName: c};
    NSSize z = [s sizeWithAttributes:a];
    [s drawAtPoint:NSMakePoint(p.x - (align == 0 ? z.width / 2 : 0), p.y - z.height / 2) withAttributes:a];
}

@interface PlotView : NSView {
@public
    std::vector<Scan> scans;  // newest last
    double range;             // metres at the outer ring
    BOOL live;
    NSString *overlay;
}
@end
@implementation PlotView
- (void)drawRect:(NSRect)dirty {
    [rgb(0.05, 0.06, 0.08) setFill];
    NSRectFill(self.bounds);
    NSPoint c = NSMakePoint(NSMidX(self.bounds), NSMidY(self.bounds));
    double R = std::min(self.bounds.size.width, self.bounds.size.height) / 2 - 34, k = R / range;
    if (R < 50) return;

    for (int i = 1; i <= 4; i++) {
        double r = R * i / 4;
        [rgb(0.45, 0.52, 0.60, i == 4 ? 0.55 : 0.30) setStroke];
        [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - r, c.y - r, 2 * r, 2 * r)] stroke];
    }
    for (int d = 0; d < 360; d += 30) {
        double a = d * M_PI / 180, x = sin(a), y = cos(a);
        NSBezierPath *p = [NSBezierPath bezierPath];
        [p moveToPoint:c];
        [p lineToPoint:NSMakePoint(c.x + R * x, c.y + R * y)];
        [rgb(0.45, 0.52, 0.60, 0.18) setStroke];
        [p stroke];
        drawText([NSString stringWithFormat:@"%d°", d], NSMakePoint(c.x + (R + 18) * x, c.y + (R + 18) * y), 12,
                 d ? dimColor() : textColor());
    }

    // Sensor angles run clockwise from the zero-degree marker, seen from above.
    size_t n = scans.size(), first = n > kTrail + 1 ? n - kTrail - 1 : 0;
    const Sample *nearest = nullptr;
    for (size_t s = first; s < n; s++) {
        bool newest = s + 1 == n;
        double alpha = (newest ? 1.0 : 0.10 + 0.28 * (s - first) / kTrail) * (live ? 1 : 0.6), z = newest ? 3.6 : 2.6;
        for (const Sample &p : scans[s].pts) {
            if (newest && (!nearest || p.m < nearest->m)) nearest = &p;
            if (p.m > range) continue;
            double a = p.deg * M_PI / 180;
            [distanceColor(p.m / range, alpha) setFill];
            NSRectFillUsingOperation(NSMakeRect(c.x + p.m * k * sin(a) - z / 2, c.y + p.m * k * cos(a) - z / 2, z, z),
                                     NSCompositingOperationSourceOver);
        }
    }
    if (nearest && nearest->m <= range) {
        double a = nearest->deg * M_PI / 180, x = c.x + nearest->m * k * sin(a), y = c.y + nearest->m * k * cos(a);
        [textColor() setStroke];
        [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(x - 7, y - 7, 14, 14)] stroke];
    }
    for (int i = 1; i <= 4; i++)
        drawText([NSString stringWithFormat:@"%g m", range * i / 4], NSMakePoint(c.x + R * i / 4 * 0.966 - 4, c.y - R * i / 4 * 0.259), 11, textColor());
    [textColor() setFill];
    [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - 4, c.y - 4, 8, 8)] fill];

    if (overlay.length) {
        NSMutableParagraphStyle *ps = [NSMutableParagraphStyle new];
        ps.alignment = NSTextAlignmentCenter;
        NSDictionary *at = @{NSFontAttributeName: [NSFont systemFontOfSize:17 weight:NSFontWeightMedium],
                             NSForegroundColorAttributeName: textColor(), NSParagraphStyleAttributeName: ps};
        NSRect t = [overlay boundingRectWithSize:NSMakeSize(420, 200) options:NSStringDrawingUsesLineFragmentOrigin attributes:at];
        NSRect f = NSMakeRect(c.x - 210, c.y - R * 0.5 - t.size.height / 2, 420, t.size.height);
        [rgb(0.12, 0.14, 0.18, 0.95) setFill];
        [[NSBezierPath bezierPathWithRoundedRect:NSInsetRect(f, -16, -12) xRadius:8 yRadius:8] fill];
        [overlay drawWithRect:f options:NSStringDrawingUsesLineFragmentOrigin attributes:at];
    }
}
@end

@interface RootView : NSView
@end
@implementation RootView
- (BOOL)isOpaque { return YES; }
- (void)drawRect:(NSRect)dirty { [rgb(0.09, 0.10, 0.13) setFill]; NSRectFill(self.bounds); }
@end

@interface LegendView : NSView
@end
@implementation LegendView
- (void)drawRect:(NSRect)dirty {
    double w = self.bounds.size.width;
    for (int i = 0; i < 60; i++) { [distanceColor(i / 59.0, 1) setFill]; NSRectFill(NSMakeRect(w * i / 60, 20, w / 60 + 1, 8)); }
    drawText(@"Near", NSMakePoint(0, 8), 11, dimColor(), 1);
    drawText(@"Far", NSMakePoint(w - 18, 8), 11, dimColor(), 1);
}
@end

// ---------------------------------------------------------------- app
@interface App : NSObject <NSApplicationDelegate, NSWindowDelegate>
@end
@implementation App {
    Sensor sensor;
    NSWindow *win;
    PlotView *plot;
    NSButton *startBtn, *stopBtn;
    NSPopUpButton *rangePop;
    NSTextField *status, *hz, *minV, *minA, *maxV, *maxA, *pts, *beyond, *info;
    NSTimer *timer;
    long drawnRev;
    State drawnState;
    double autoRange;
    Clock::time_point bigSince;
    dispatch_source_t sigs[2];
    bool testFailed;            // --self-test has not (yet) passed
    std::string problem;        // why Start is unavailable, "" if the sensor is ready
    Clock::time_point checked;
}

static NSTextField *label(NSString *s, double size, NSColor *c, NSFontWeight w = NSFontWeightRegular) {
    NSTextField *t = [NSTextField labelWithString:s];
    t.font = [NSFont monospacedDigitSystemFontOfSize:size weight:w];
    t.textColor = c;
    return t;
}

- (void)applicationDidFinishLaunching:(NSNotification *)n {
    NSMenu *bar = [NSMenu new], *appMenu = [NSMenu new], *scanMenu = [[NSMenu alloc] initWithTitle:@"Scan"],
           *winMenu = [[NSMenu alloc] initWithTitle:@"Window"];
    [appMenu addItemWithTitle:@"About RPLIDAR C1 Viewer" action:@selector(orderFrontStandardAboutPanel:) keyEquivalent:@""];
    [appMenu addItem:NSMenuItem.separatorItem];
    [appMenu addItemWithTitle:@"Hide RPLIDAR C1 Viewer" action:@selector(hide:) keyEquivalent:@"h"];
    [appMenu addItem:NSMenuItem.separatorItem];
    [appMenu addItemWithTitle:@"Quit RPLIDAR C1 Viewer" action:@selector(terminate:) keyEquivalent:@"q"];
    [scanMenu addItemWithTitle:@"Start" action:@selector(start:) keyEquivalent:@"r"].target = self;
    [scanMenu addItemWithTitle:@"Stop" action:@selector(stop:) keyEquivalent:@"."].target = self;
    [winMenu addItemWithTitle:@"Close" action:@selector(performClose:) keyEquivalent:@"w"];
    [winMenu addItemWithTitle:@"Minimize" action:@selector(performMiniaturize:) keyEquivalent:@"m"];
    [winMenu addItemWithTitle:@"Zoom" action:@selector(performZoom:) keyEquivalent:@""];
    for (NSMenu *m in @[appMenu, scanMenu, winMenu]) { NSMenuItem *it = [NSMenuItem new]; it.submenu = m; [bar addItem:it]; }
    NSApp.mainMenu = bar;
    NSApp.windowsMenu = winMenu;

    win = [[NSWindow alloc] initWithContentRect:NSMakeRect(0, 0, 1060, 760)
        styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable | NSWindowStyleMaskResizable
        backing:NSBackingStoreBuffered defer:NO];
    win.title = @"RPLIDAR C1 Viewer";
    win.releasedWhenClosed = NO;
    win.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
    win.backgroundColor = rgb(0.09, 0.10, 0.13);
    win.contentMinSize = NSMakeSize(760, 620);
    win.delegate = self;

    plot = [PlotView new];
    autoRange = plot->range = 4;
    plot->overlay = @"";

    startBtn = [NSButton buttonWithTitle:@"Start" target:self action:@selector(start:)];
    stopBtn = [NSButton buttonWithTitle:@"Stop" target:self action:@selector(stop:)];
    for (NSButton *b in @[startBtn, stopBtn]) { b.controlSize = NSControlSizeLarge; [b.widthAnchor constraintEqualToConstant:96].active = YES; }
    startBtn.keyEquivalent = @"\r";
    stopBtn.keyEquivalent = @"\e";
    rangePop = [NSPopUpButton new];
    [rangePop addItemsWithTitles:@[@"Auto", @"1 m", @"2 m", @"4 m", @"8 m", @"16 m"]];
    rangePop.target = self; rangePop.action = @selector(redraw:);
    [rangePop setAccessibilityLabel:@"Display range"];

    status = label(@"Stopped", 15, textColor(), NSFontWeightSemibold);
    hz = label(@"–", 34, textColor()); minV = label(@"–", 34, textColor()); maxV = label(@"–", 34, textColor());
    minA = label(@" ", 12, dimColor()); maxA = label(@" ", 12, dimColor());
    pts = label(@"–", 15, textColor());
    beyond = label(@" ", 12, dimColor());
    info = label(@"Sensor not connected", 12, dimColor());
    info.lineBreakMode = NSLineBreakByTruncatingTail;
    [info setContentCompressionResistancePriority:1 forOrientation:NSLayoutConstraintOrientationHorizontal];
    LegendView *legend = [LegendView new];
    [legend.heightAnchor constraintEqualToConstant:30].active = YES;
    [legend.widthAnchor constraintEqualToConstant:200].active = YES;

    NSStackView *buttons = [NSStackView stackViewWithViews:@[startBtn, stopBtn]];
    NSStackView *side = [NSStackView stackViewWithViews:@[buttons, status,
        label(@"Scan frequency", 13, dimColor()), hz,
        label(@"Minimum distance", 13, dimColor()), minV, minA,
        label(@"Maximum distance", 13, dimColor()), maxV, maxA,
        label(@"Points with a distance", 13, dimColor()), pts,
        label(@"Display range", 13, dimColor()), rangePop, beyond, legend]];
    side.orientation = NSUserInterfaceLayoutOrientationVertical;
    side.alignment = NSLayoutAttributeLeading;
    side.spacing = 4;
    for (NSView *v in @[buttons, status, hz, minA, maxA, pts, beyond]) [side setCustomSpacing:18 afterView:v];

    NSView *root = [RootView new];
    win.contentView = root;
    for (NSView *v in @[plot, side, info]) { v.translatesAutoresizingMaskIntoConstraints = NO; [root addSubview:v]; }
    [NSLayoutConstraint activateConstraints:@[
        [plot.leadingAnchor constraintEqualToAnchor:root.leadingAnchor],
        [plot.topAnchor constraintEqualToAnchor:root.topAnchor],
        [plot.bottomAnchor constraintEqualToAnchor:info.topAnchor constant:-8],
        [plot.trailingAnchor constraintEqualToAnchor:side.leadingAnchor constant:-20],
        [side.topAnchor constraintEqualToAnchor:root.topAnchor constant:20],
        [side.trailingAnchor constraintEqualToAnchor:root.trailingAnchor constant:-20],
        [side.widthAnchor constraintEqualToConstant:210],
        [info.leadingAnchor constraintEqualToAnchor:root.leadingAnchor constant:14],
        [info.trailingAnchor constraintEqualToAnchor:root.trailingAnchor constant:-14],
        [info.bottomAnchor constraintEqualToAnchor:root.bottomAnchor constant:-10]]];
    [win center];
    [win setFrameAutosaveName:@"main"];
    [win makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];

    drawnRev = -1; drawnState = State::Failed;
    timer = [NSTimer timerWithTimeInterval:1 / 30.0 target:self selector:@selector(tick) userInfo:nil repeats:YES];
    [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];
    int nums[2] = {SIGINT, SIGTERM};  // stop the motor on Ctrl+C or kill too
    for (int i = 0; i < 2; i++) {
        signal(nums[i], SIG_IGN);
        sigs[i] = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, nums[i], 0, dispatch_get_main_queue());
        dispatch_source_set_event_handler(sigs[i], ^{ [NSApp terminate:nil]; });
        dispatch_resume(sigs[i]);
    }
    if ([NSProcessInfo.processInfo.arguments containsObject:@"--self-test"]) [self selfTest];
}

- (BOOL)validateMenuItem:(NSMenuItem *)i {
    if (i.action == @selector(start:)) return startBtn.enabled;
    if (i.action == @selector(stop:)) return stopBtn.enabled;
    return YES;
}
- (BOOL)applicationShouldHandleReopen:(NSApplication *)a hasVisibleWindows:(BOOL)v {
    if (!v) [win makeKeyAndOrderFront:nil];
    return YES;
}

- (void)start:(id)s { sensor.start(); [self tick]; }
- (void)stop:(id)s { sensor.stop(); [self tick]; }
- (void)redraw:(id)s { drawnRev = -1; [self tick]; }

- (void)tick {
    State st; std::string msg, inf; long rev; std::vector<Scan> sc; double freq = 0;
    bool busy = sensor.busy();
    if (busy) problem.clear();
    else if (secondsSince(checked) > 1) {  // look for the sensor once a second while not scanning
        std::string port, now = checkPort(port);
        if (now.empty() && !problem.empty()) sensor.clearFailure();
        if (now != problem && !now.empty()) fprintf(stderr, "%s\n", now.c_str());
        problem = now; checked = Clock::now();
    }
    {
        std::lock_guard<std::mutex> l(sensor.mu);
        st = sensor.state; msg = sensor.message; inf = sensor.info; rev = sensor.revolutions;
        if (sensor.times.size() > 1)
            freq = (sensor.times.size() - 1) / std::chrono::duration<double>(sensor.times.back() - sensor.times.front()).count();
        if (rev != drawnRev || st != drawnState) sc.assign(sensor.scans.begin(), sensor.scans.end());
    }
    bool blocked = !busy && !problem.empty();
    if (blocked) { st = State::Failed; msg = problem; }
    startBtn.enabled = !busy && !blocked;
    stopBtn.enabled = busy && st != State::Stopping;
    BOOL live = st == State::Scanning;
    NSString *m = @(msg.c_str());
    NSString *over = live ? @"" : (st == State::Idle && rev > 0) ? @"Stopped. Showing the last scan, not live." : m;
    if (rev == drawnRev && st == drawnState && [over isEqualToString:plot->overlay]) return;
    drawnRev = rev; drawnState = st;

    status.stringValue = live ? @"● Live" : blocked ? @"Sensor unavailable" : st == State::Failed ? @"Problem" : busy ? m : @"Stopped";
    status.textColor = live ? rgb(0.35, 0.90, 0.50) : st == State::Failed ? rgb(1, 0.50, 0.42) : textColor();
    info.stringValue = !inf.empty() && !blocked ? @(inf.c_str()) : @"Sensor unavailable";
    if (inf.empty() && !blocked) info.stringValue = @"Sensor detected";
    hz.stringValue = live && freq > 0 ? [NSString stringWithFormat:@"%.1f Hz", freq] : @"–";

    // Minimum and maximum over the last second of data, so the numbers are readable.
    const Sample *lo = nullptr, *hi = nullptr;
    std::vector<float> d;
    for (const Scan &s : sc) {
        if (std::chrono::duration<double>(sc.back().t - s.t).count() > 1.0) continue;
        for (const Sample &p : s.pts) {
            if (!lo || p.m < lo->m) lo = &p;
            if (!hi || p.m > hi->m) hi = &p;
            d.push_back(p.m);
        }
    }
    minV.stringValue = lo ? [NSString stringWithFormat:@"%.2f m", lo->m] : @"–";
    maxV.stringValue = hi ? [NSString stringWithFormat:@"%.2f m", hi->m] : @"–";
    minA.stringValue = lo ? [NSString stringWithFormat:@"at %.0f°, last second", lo->deg] : @" ";
    maxA.stringValue = hi ? [NSString stringWithFormat:@"at %.0f°, last second", hi->deg] : @" ";
    pts.stringValue = sc.empty() ? @"–" : [NSString stringWithFormat:@"%zu of %zu", sc.back().pts.size(), sc.back().total];

    if (!d.empty()) {  // auto range: fits 90% of points, grows at once, shrinks after 2 s
        std::nth_element(d.begin(), d.begin() + d.size() * 9 / 10, d.end());
        double q = d[d.size() * 9 / 10], want = 16;
        for (double r : {8., 4., 2., 1.}) if (q <= r) want = r;
        if (want >= autoRange) { autoRange = want; bigSince = Clock::now(); }
        else if (secondsSince(bigSince) > 2) autoRange = want;
    }
    NSInteger i = rangePop.indexOfSelectedItem;
    plot->range = i == 0 ? autoRange : std::pow(2.0, i - 1);
    size_t out = 0;
    if (!sc.empty()) for (const Sample &p : sc.back().pts) out += p.m > plot->range;
    beyond.stringValue = out ? [NSString stringWithFormat:@"%zu points beyond %g m", out, plot->range] : @" ";
    plot->live = live;
    plot->overlay = over;
    plot->scans = std::move(sc);
    plot.needsDisplay = YES;
}

- (void)windowWillClose:(NSNotification *)n { [NSApp terminate:nil]; }
- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)a {
    [timer invalidate];
    sensor.stop();
    for (int i = 0; i < 80 && sensor.busy(); i++) usleep(100000);
    if (sensor.busy()) _exit(1);  // SDK stuck, do not hang the Mac app
    sensor.finish();
    if (testFailed) exit(1);  // the motor is off by now
    return NSTerminateNow;
}

// --self-test <dir>: clicks the real buttons with the real sensor and saves pictures of the window.
- (void)snap:(NSString *)name {
    NSArray *args = NSProcessInfo.processInfo.arguments;
    NSString *dir = args[[args indexOfObject:@"--self-test"] + 1];
    NSView *v = win.contentView;
    NSBitmapImageRep *r = [v bitmapImageRepForCachingDisplayInRect:v.bounds];
    [v cacheDisplayInRect:v.bounds toBitmapImageRep:r];
    [[r representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:[dir stringByAppendingPathComponent:name] atomically:YES];
    printf("%-10s status=%s | hz=%s | min=%s %s | max=%s %s | points=%s | start=%d stop=%d | revolutions=%ld | %s\n", name.UTF8String,
           status.stringValue.UTF8String, hz.stringValue.UTF8String, minV.stringValue.UTF8String, minA.stringValue.UTF8String,
           maxV.stringValue.UTF8String, maxA.stringValue.UTF8String, pts.stringValue.UTF8String, startBtn.enabled, stopBtn.enabled,
           sensor.revolutions, plot->overlay.UTF8String);
    fflush(stdout);
}
// Ends the self-test with an error unless the sensor is scanning and the latest revolution has points.
- (BOOL)checkLive {
    std::string why;
    {
        std::lock_guard<std::mutex> l(sensor.mu);
        if (sensor.state != State::Scanning) why = sensor.message;
        else if (sensor.scans.empty() || sensor.scans.back().pts.empty()) why = "The sensor is scanning, but no points were received.";
    }
    if (why.empty()) return YES;
    fprintf(stderr, "Self-test FAILED: %s\n", why.c_str());
    [NSApp terminate:nil];
    return NO;
}
- (void)selfTest {
    testFailed = true;
    void (^at)(double, dispatch_block_t) = ^(double s, dispatch_block_t b) {
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(s * NSEC_PER_SEC)), dispatch_get_main_queue(), b);
    };
    at(0.5, ^{
        [self snap:@"0_idle.png"];
        if (!self->problem.empty()) { fprintf(stderr, "Self-test stopped: the sensor is not available.\n"); exit(1); }
        [self->startBtn performClick:nil];
    });
    at(9, ^{ [self snap:@"1_live.png"]; [self checkLive]; });
    at(14, ^{ [self snap:@"2_live.png"]; if ([self checkLive]) [self->stopBtn performClick:nil]; });
    at(17, ^{ [self snap:@"3_stopped.png"]; [self->startBtn performClick:nil]; });
    at(24, ^{
        [self snap:@"4_restarted.png"];
        if (![self checkLive]) return;
        self->testFailed = false;
        printf("Self-test passed.\n");
        [NSApp terminate:nil];
    });
}
@end

static int usage(const std::string &error) {
    if (!error.empty()) fprintf(stderr, "c1_viewer: %s\n\n", error.c_str());
    fprintf(error.empty() ? stdout : stderr,
        "RPLIDAR C1 Viewer: live view of an RPLIDAR C1 on macOS.\n\n"
        "usage: c1_viewer [--port PORT] [--baud RATE] [--self-test FOLDER]\n\n"
        "  --port PORT         serial port, for example /dev/cu.usbserial-XXXX\n"
        "                      (default: found by its USB ID, 10c4:ea60)\n"
        "  --baud RATE         baud rate (default: %d, the only rate the C1 uses)\n"
        "  --self-test FOLDER  START THE MOTOR, scan for about 25 s and save pictures of\n"
        "                      the window in FOLDER, which must exist\n"
        "  --help              show this text\n", kBaud);
    return error.empty() ? 0 : 2;
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") return usage("");
        if (a.compare(0, 5, "-psn_") == 0) continue;  // added by some macOS versions
        if (a != "--port" && a != "--baud" && a != "--self-test") return usage("unknown option " + a);
        std::string v = i + 1 < argc ? argv[++i] : "";
        if (v.empty() || v.compare(0, 2, "--") == 0)
            return usage(a + (a == "--port" ? " needs a serial port" : a == "--baud" ? " needs a number" : " needs an existing folder"));
        if (a == "--port") {
            gPort = v;
        } else if (a == "--baud") {
            if (v.size() > 7 || v.find_first_not_of("0123456789") != std::string::npos || atoi(v.c_str()) == 0)
                return usage("--baud " + v + " is not a valid baud rate");
            gBaud = atoi(v.c_str());
            if (gBaud != kBaud) fprintf(stderr, "Warning: the RPLIDAR C1 uses %d baud, not %d.\n", kBaud, gBaud);
        } else {
            struct stat st;
            if (stat(v.c_str(), &st) != 0 || !S_ISDIR(st.st_mode) || access(v.c_str(), W_OK) != 0)
                return usage("--self-test: " + v + " is not a folder that can be written to");
        }
    }
    @autoreleasepool {
        NSApplication *app = NSApplication.sharedApplication;
        app.activationPolicy = NSApplicationActivationPolicyRegular;
        App *d = [App new];
        app.delegate = d;
        [app run];
    }
}
