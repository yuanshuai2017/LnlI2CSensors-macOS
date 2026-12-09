// SPDX-License-Identifier: MIT
// MegaBookSensors.m — Native macOS Menu Bar App for H3C MegaBook 14
// Combines live BMI323 auto-rotation + silky 60 Hz CM3218 auto-brightness + status bar controls.

#import <Cocoa/Cocoa.h>
#import <CoreGraphics/CoreGraphics.h>
#include <dlfcn.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

typedef int32_t (*DisplayServicesGetBrightnessFn)(CGDirectDisplayID display, float *brightness);
typedef int32_t (*DisplayServicesSetBrightnessFn)(CGDirectDisplayID display, float brightness);
typedef int32_t (*DisplayServicesHasALCFn)(CGDirectDisplayID display);
typedef int32_t (*DisplayServicesALCEnabledFn)(CGDirectDisplayID display, bool *enabled);
typedef int32_t (*DisplayServicesEnableALCFn)(CGDirectDisplayID display, bool enable);

static NSString *const kBundleID = @"io.github.megabook.sensors";
static NSString *const kLaunchAgentLabel = @"io.github.megabook.sensors";
static NSString *const kLegacyDaemonLabel = @"io.github.megabook.lnl-sensor-daemon";

typedef struct {
    int32_t x, y, z;
    int32_t rx, ry, rz;
    int valid;
    uint32_t seq;
} AccelSample;

typedef struct {
    uint64_t mlux;
    uint32_t raw;
    uint32_t conf;
    int valid;
    uint32_t seq;
} AlsSample;

typedef struct {
    int kextOnline;
    int accelValid;
    int alsValid;
    int32_t ax, ay, az;
    int curDeg;
    int wantDeg;
    double lux;
    double emaLux;
    float brightness;
    float targetBr;
    float userScale;
    int alsRamping;
    int nativeAlsAvailable;
    int nativeAlsEnabled;
} SensorSnapshot;

// Shared atomic / locked state between engine thread and UI thread
static atomic_int gRunning = 1;
static atomic_int gEnableRotate = 1;
static atomic_int gEnableAppAls = 0; // Explicit opt-in only; never hijack when native macOS auto-brightness is turned off
static atomic_int gSwapPortrait = 0;
static atomic_int gResetScaleReq = 0;
static atomic_int gManualDegReq = -1; // -1 = none, else 0/90/180/270

static pthread_mutex_t gSnapLock = PTHREAD_MUTEX_INITIALIZER;
static SensorSnapshot gSnap = {0};
static char gRotateBin[1024] = "/Applications/MegaBookSensors.app/Contents/MacOS/rotate_display";

static double nowSec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static int fileExistsC(const char *path) {
    struct stat st;
    return path && path[0] && stat(path, &st) == 0;
}

static int readSysctlStr(const char *name, char *buf, size_t len) {
    size_t sz = len - 1;
    if (sysctlbyname(name, buf, &sz, NULL, 0) != 0) return -1;
    buf[sz] = '\0';
    return 0;
}

static CGDirectDisplayID findBuiltinDisplay(void) {
    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(16, displays, &count) == kCGErrorSuccess) {
        for (uint32_t i = 0; i < count; i++) {
            if (CGDisplayIsBuiltin(displays[i])) return displays[i];
        }
    }
    return CGMainDisplayID();
}

static int readAccel(AccelSample *a) {
    char buf[160];
    if (readSysctlStr("debug.lnlsensors.accel", buf, sizeof(buf)) != 0) return -1;
    if (sscanf(buf, "%d %d %d %d %d %d %d %u",
               &a->x, &a->y, &a->z, &a->rx, &a->ry, &a->rz, &a->valid, &a->seq) != 8)
        return -1;
    return a->valid ? 0 : -1;
}

static int readAls(AlsSample *l) {
    char buf[128];
    if (readSysctlStr("debug.lnlsensors.als", buf, sizeof(buf)) != 0) return -1;
    if (sscanf(buf, "%llu %u %x %d %u",
               (unsigned long long *)&l->mlux, &l->raw, &l->conf, &l->valid, &l->seq) != 5)
        return -1;
    return l->valid ? 0 : -1;
}

static int classifyOrientation(int32_t x, int32_t y, int32_t z, int swapPortrait) {
    const double dx = (double)x, dy = (double)y, dz = (double)z;
    const double mag = sqrt(dx * dx + dy * dy + dz * dz);
    if (mag < 700.0 || mag > 1350.0) return -1;
    if (fabs(dz) / mag > 0.88) return -1; // Flat-on-desk gate

    const double ax = fabs(dx), ay = fabs(dy);
    if (ay > ax * 1.55) {
        return (dy < 0.0) ? 0 : 180;
    }
    if (ax > ay * 1.55) {
        if (swapPortrait) return (dx > 0.0) ? 270 : 90;
        return (dx > 0.0) ? 90 : 270;
    }
    return -1;
}

static float baseBrightnessForLux(double lux) {
    if (lux < 0.0) lux = 0.0;
    double b = 0.15 + 0.37 * log10(lux + 1.0);
    if (b < 0.15) b = 0.15;
    if (b > 1.00) b = 1.00;
    return (float)b;
}

static int runRotateCmd(const char *rotateBin, int deg) {
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        char degStr[16];
        snprintf(degStr, sizeof(degStr), "%d", deg);
        execl(rotateBin, rotateBin, "set", degStr, (char *)NULL);
        _exit(127);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) < 0) return -1;
    return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : -1;
}

static void syncTouchRotation(int deg) {
    if (deg != 0 && deg != 90 && deg != 180 && deg != 270) return;
    static int lastSynced = -1;
    if (deg == lastSynced) return;
    int v = deg;
    if (sysctlbyname("debug.lnltouch.rotation", NULL, NULL, &v, sizeof(v)) == 0) {
        lastSynced = deg;
    }
}

static void *sensorEngineThread(void *arg) {
    (void)arg;
    void *ds = dlopen("/System/Library/PrivateFrameworks/DisplayServices.framework/DisplayServices", RTLD_LAZY);
    DisplayServicesGetBrightnessFn dsGet = ds ? (DisplayServicesGetBrightnessFn)dlsym(ds, "DisplayServicesGetBrightness") : NULL;
    DisplayServicesSetBrightnessFn dsSet = ds ? (DisplayServicesSetBrightnessFn)dlsym(ds, "DisplayServicesSetBrightness") : NULL;
    DisplayServicesHasALCFn dsHasAlc = ds ? (DisplayServicesHasALCFn)dlsym(ds, "DisplayServicesHasAmbientLightCompensation") : NULL;
    DisplayServicesALCEnabledFn dsAlcEnabled = ds ? (DisplayServicesALCEnabledFn)dlsym(ds, "DisplayServicesAmbientLightCompensationEnabled") : NULL;

    CGDirectDisplayID initDisp = findBuiltinDisplay();
    int curDeg = (int)CGDisplayRotation(initDisp);
    int lastGravityDeg = -1;
    int manualOverrideHold = 0;
    int pendingDeg = -1;
    double pendingSince = 0.0;
    double lastRotateAt = 0.0;
    double lastAccelTick = 0.0;

    AccelSample acc = {0};
    AlsSample lastAls = {0};
    uint32_t prevAlsSeq = 0;
    double emaLux = -1.0;
    float userScale = 1.0f;
    float lastSetBr = -1.0f;
    float curBr = -1.0f;
    float targetBr = -1.0f;
    int alsRamping = 0;
    double manualPauseUntil = 0.0;
    double lastAlsTick = 0.0;

    // Sync flag file paths so external CLI/scripts (touch rotate.lock) also pause cleanly
    const char *home = getenv("HOME");
    char rotLockPath[512] = "", appAlsPath[512] = "";
    if (home && home[0]) {
        snprintf(rotLockPath, sizeof(rotLockPath), "%s/.config/lnl-sensors/rotate.lock", home);
        snprintf(appAlsPath, sizeof(appAlsPath), "%s/.config/lnl-sensors/app_als.on", home);
    }

    while (atomic_load(&gRunning)) {
        const double t = nowSec();
        CGDirectDisplayID mainDisp = findBuiltinDisplay();
        if (rotLockPath[0]) atomic_store(&gEnableRotate, fileExistsC(rotLockPath) ? 0 : 1);
        if (appAlsPath[0]) atomic_store(&gEnableAppAls, fileExistsC(appAlsPath) ? 1 : 0);

        if (CGDisplayIsAsleep(mainDisp)) {
            pendingDeg = -1;
            alsRamping = 0;
            usleep(500000);
            continue;
        }

        // Handle manual rotation button click from UI immediately
        int manualReq = atomic_exchange(&gManualDegReq, -1);
        if (manualReq >= 0) {
            if (runRotateCmd(gRotateBin, manualReq) == 0) {
                curDeg = manualReq;
            }
            lastRotateAt = nowSec();
            pendingDeg = -1;
        }

        int accOk = 0;
        int wantDeg = -1;
        // ---- 1. Accelerometer / Auto-rotation (5 Hz) ----
        if ((t - lastAccelTick) >= 0.20) {
            lastAccelTick = t;
            accOk = (readAccel(&acc) == 0);
            if (t - lastRotateAt > 1.5) {
                int liveDeg = (int)CGDisplayRotation(mainDisp);
                if (liveDeg != curDeg) {
                    // External manual rotation (e.g. macOS System Settings -> Displays)!
                    // Respect user's manual choice until physical gravity orientation changes.
                    curDeg = liveDeg;
                    manualOverrideHold = 1;
                    pendingDeg = -1;
                }
            }
            syncTouchRotation(curDeg);

            if (accOk) {
                wantDeg = classifyOrientation(acc.x, acc.y, acc.z, atomic_load(&gSwapPortrait));
                if (wantDeg >= 0) {
                    if (lastGravityDeg < 0) lastGravityDeg = wantDeg;
                    else if (wantDeg != lastGravityDeg) {
                        lastGravityDeg = wantDeg;
                        manualOverrideHold = 0;
                    }
                }
            }
            if (atomic_load(&gEnableRotate) && accOk && !manualOverrideHold) {
                if (wantDeg >= 0 && wantDeg != curDeg && (t - lastRotateAt) > 1.2) {
                    if (wantDeg != pendingDeg) {
                        pendingDeg = wantDeg;
                        pendingSince = t;
                    } else if ((t - pendingSince) >= 0.50) {
                        if (runRotateCmd(gRotateBin, wantDeg) == 0) {
                            curDeg = wantDeg;
                        }
                        lastRotateAt = nowSec();
                        pendingDeg = -1;
                    }
                } else {
                    pendingDeg = -1;
                }
            } else {
                pendingDeg = -1;
            }
        } else {
            accOk = acc.valid;
            if (accOk) wantDeg = classifyOrientation(acc.x, acc.y, acc.z, atomic_load(&gSwapPortrait));
        }

        // ---- 2. ALS sample & 60 Hz silky auto-brightness ----
        if ((t - lastAlsTick) >= 0.25) {
            lastAlsTick = t;
            if (readAls(&lastAls) == 0) {
                const double lux = (double)lastAls.mlux / 1000.0;
                if (emaLux < 0.0) {
                    emaLux = lux;
                    prevAlsSeq = lastAls.seq;
                } else if (lastAls.seq != prevAlsSeq) {
                    prevAlsSeq = lastAls.seq;
                    emaLux = 0.75 * lux + 0.25 * emaLux;
                }
            }
        }

        float actualBr = 0.0f;
        int gotBr = (dsGet && dsGet(mainDisp, &actualBr) == 0);
        if (gotBr && curBr < 0.0f) curBr = actualBr;

        if (atomic_exchange(&gResetScaleReq, 0)) {
            userScale = 1.0f;
            manualPauseUntil = 0.0;
            if (gotBr) lastSetBr = curBr = actualBr;
        }

        int nativeAlsAvail = 0;
        int nativeAlsOn = 0;
        if (dsHasAlc && dsHasAlc(mainDisp)) {
            nativeAlsAvail = 1;
            bool en = false;
            if (dsAlcEnabled && dsAlcEnabled(mainDisp, &en) == 0 && en) nativeAlsOn = 1;
        }

        if (!nativeAlsOn && atomic_load(&gEnableAppAls) && dsGet && dsSet && gotBr && emaLux >= 0.0) {
            const float base = baseBrightnessForLux(emaLux);
            if (lastSetBr < 0.0f) {
                userScale = actualBr / base;
                if (userScale < 0.45f) userScale = 0.45f;
                if (userScale > 2.20f) userScale = 2.20f;
                lastSetBr = curBr = actualBr;
            } else if (fabsf(actualBr - lastSetBr) > 0.020f) {
                alsRamping = 0;
                userScale = actualBr / base;
                if (userScale < 0.45f) userScale = 0.45f;
                if (userScale > 2.20f) userScale = 2.20f;
                lastSetBr = curBr = actualBr;
                manualPauseUntil = t + 8.0;
            }

            targetBr = base * userScale;
            if (targetBr < 0.10f) targetBr = 0.10f;
            if (targetBr > 1.00f) targetBr = 1.00f;

            if (t >= manualPauseUntil) {
                if (!alsRamping && fabsf(targetBr - actualBr) >= 0.030f) {
                    alsRamping = 1;
                    curBr = actualBr;
                }
                if (alsRamping) {
                    const float diff = targetBr - curBr;
                    float step = diff * 0.065f;
                    if (step >  0.0070f) step =  0.0070f;
                    if (step < -0.0070f) step = -0.0070f;
                    if (fabsf(step) < 0.0010f) step = (diff > 0.0f) ? 0.0010f : -0.0010f;

                    if (fabsf(diff) <= fabsf(step) || fabsf(diff) < 0.0012f) {
                        curBr = targetBr;
                        alsRamping = 0;
                    } else {
                        curBr += step;
                    }
                    dsSet(mainDisp, curBr);
                    lastSetBr = curBr;
                }
            }
        } else {
            alsRamping = 0;
            if (gotBr) lastSetBr = curBr = actualBr;
        }

        // Publish snapshot for menu bar UI
        pthread_mutex_lock(&gSnapLock);
        gSnap.kextOnline = (acc.valid || lastAls.valid) ? 1 : 0;
        gSnap.accelValid = acc.valid;
        gSnap.alsValid = lastAls.valid;
        gSnap.ax = acc.x; gSnap.ay = acc.y; gSnap.az = acc.z;
        gSnap.curDeg = curDeg;
        gSnap.wantDeg = wantDeg;
        gSnap.lux = (double)lastAls.mlux / 1000.0;
        gSnap.emaLux = emaLux < 0.0 ? 0.0 : emaLux;
        gSnap.brightness = gotBr ? (alsRamping ? curBr : actualBr) : 0.0f;
        gSnap.targetBr = targetBr < 0.0f ? gSnap.brightness : targetBr;
        gSnap.userScale = userScale;
        gSnap.alsRamping = alsRamping;
        gSnap.nativeAlsAvailable = nativeAlsAvail;
        gSnap.nativeAlsEnabled = nativeAlsOn;
        pthread_mutex_unlock(&gSnapLock);

        usleep(alsRamping ? 16000 : 200000);
    }

    if (ds) dlclose(ds);
    return NULL;
}

// ---- Config file sync (~/.config/lnl-sensors/) ----
static NSString *cfgDirPath(void) {
    NSString *dir = [NSHomeDirectory() stringByAppendingPathComponent:@".config/lnl-sensors"];
    [[NSFileManager defaultManager] createDirectoryAtPath:dir
                              withIntermediateDirectories:YES
                                               attributes:nil
                                                    error:nil];
    return dir;
}

static NSString *cfgFilePath(NSString *name) {
    return [cfgDirPath() stringByAppendingPathComponent:name];
}

static void setFlagFile(NSString *name, BOOL present) {
    NSString *path = cfgFilePath(name);
    NSFileManager *fm = [NSFileManager defaultManager];
    if (present) {
        [fm createFileAtPath:path contents:[NSData data] attributes:nil];
    } else {
        [fm removeItemAtPath:path error:nil];
    }
}

static NSString *launchAgentPlistPath(void) {
    return [NSHomeDirectory() stringByAppendingPathComponent:
            [NSString stringWithFormat:@"Library/LaunchAgents/%@.plist", kLaunchAgentLabel]];
}

static BOOL isLaunchAgentEnabled(void) {
    return [[NSFileManager defaultManager] fileExistsAtPath:launchAgentPlistPath()];
}

static void setLaunchAgentEnabled(BOOL enabled) {
    NSString *plistPath = launchAgentPlistPath();
    NSString *uid = [NSString stringWithFormat:@"%u", (unsigned)getuid()];
    NSFileManager *fm = [NSFileManager defaultManager];

    // Remove legacy CLI daemon plist if present so they never conflict
    NSString *legacyPlist = [NSHomeDirectory() stringByAppendingPathComponent:
                             [NSString stringWithFormat:@"Library/LaunchAgents/%@.plist", kLegacyDaemonLabel]];
    if ([fm fileExistsAtPath:legacyPlist]) {
        NSTask *t = [[NSTask alloc] init];
        t.executableURL = [NSURL fileURLWithPath:@"/bin/launchctl"];
        t.arguments = @[@"bootout", [NSString stringWithFormat:@"gui/%@/%@", uid, kLegacyDaemonLabel]];
        @try { [t launchAndReturnError:nil]; [t waitUntilExit]; } @catch (NSException *e) {}
        [fm removeItemAtPath:legacyPlist error:nil];
    }

    if (!enabled) {
        NSTask *t = [[NSTask alloc] init];
        t.executableURL = [NSURL fileURLWithPath:@"/bin/launchctl"];
        t.arguments = @[@"bootout", [NSString stringWithFormat:@"gui/%@/%@", uid, kLaunchAgentLabel]];
        @try { [t launchAndReturnError:nil]; [t waitUntilExit]; } @catch (NSException *e) {}
        [fm removeItemAtPath:plistPath error:nil];
        return;
    }

    NSString *dir = [plistPath stringByDeletingLastPathComponent];
    [fm createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];

    NSString *execPath = [[NSBundle mainBundle] executablePath];
    NSDictionary *plist = @{
        @"Label": kLaunchAgentLabel,
        @"ProgramArguments": @[execPath],
        @"RunAtLoad": @YES,
        @"KeepAlive": @NO,
        @"ProcessType": @"Interactive"
    };
    [plist writeToFile:plistPath atomically:YES];
}

// ---- App Delegate / Menu Bar UI ----
@interface AppDelegate : NSObject <NSApplicationDelegate, NSMenuDelegate>
@property (strong) NSStatusItem *statusItem;
@property (strong) NSMenu *menu;
@property (strong) NSMenuItem *statusHeaderItem;
@property (strong) NSMenuItem *sensorMetricsItem;
@property (strong) NSMenuItem *accelDetailItem;
@property (strong) NSMenuItem *autoRotateItem;
@property (strong) NSMenuItem *autoAlsItem;
@property (strong) NSMenuItem *appAlsItem;
@property (strong) NSMenuItem *touchEnableItem;
@property (strong) NSMenuItem *touchOneFingerScrollItem;
@property (strong) NSMenuItem *touchMt2Item;
@property (strong) NSMenuItem *rot0Item;
@property (strong) NSMenuItem *rot90Item;
@property (strong) NSMenuItem *rot180Item;
@property (strong) NSMenuItem *rot270Item;
@property (strong) NSMenuItem *swapPortraitItem;
@property (strong) NSMenuItem *launchAtLoginItem;
@property (strong) NSTimer *menuTimer;
@property (assign) pthread_t engineThread;
@property (assign) BOOL engineStarted;
@end

@implementation AppDelegate

- (void)loadInitialFlags {
    NSFileManager *fm = [NSFileManager defaultManager];
    atomic_store(&gEnableRotate, [fm fileExistsAtPath:cfgFilePath(@"rotate.lock")] ? 0 : 1);
    atomic_store(&gEnableAppAls, [fm fileExistsAtPath:cfgFilePath(@"app_als.on")] ? 1 : 0);
    atomic_store(&gSwapPortrait, [fm fileExistsAtPath:cfgFilePath(@"swap_portrait")] ? 1 : 0);

    NSString *bundledRotate = [[NSBundle mainBundle] pathForAuxiliaryExecutable:@"rotate_display"];
    if (bundledRotate && fileExistsC([bundledRotate UTF8String])) {
        strlcpy(gRotateBin, [bundledRotate UTF8String], sizeof(gRotateBin));
    }
}

- (NSImage *)symbolImage:(NSString *)primary fallback:(NSString *)fallback {
    NSImage *img = [NSImage imageWithSystemSymbolName:primary accessibilityDescription:@"MegaBook Sensors"];
    if (!img && fallback) {
        img = [NSImage imageWithSystemSymbolName:fallback accessibilityDescription:@"MegaBook Sensors"];
    }
    if (img) {
        NSImageSymbolConfiguration *cfg = [NSImageSymbolConfiguration configurationWithPointSize:14 weight:NSFontWeightMedium];
        img = [img imageWithSymbolConfiguration:cfg];
        [img setTemplate:YES];
    }
    return img;
}

- (void)updateStatusIcon {
    NSStatusBarButton *btn = self.statusItem.button;
    if (!btn) return;
    SensorSnapshot s;
    pthread_mutex_lock(&gSnapLock);
    s = gSnap;
    pthread_mutex_unlock(&gSnapLock);
    int rotOn = atomic_load(&gEnableRotate);
    int alsOn = s.nativeAlsEnabled || atomic_load(&gEnableAppAls);

    NSImage *icon = nil;
    if (!rotOn && !alsOn) {
        icon = [self symbolImage:@"lock.fill" fallback:@"lock"];
    } else if (!rotOn) {
        icon = [self symbolImage:@"lock.rotation" fallback:@"sun.max"];
    } else {
        icon = [self symbolImage:@"rectangle.portrait.rotate" fallback:@"rotate.right"];
    }
    if (icon) {
        btn.image = icon;
        btn.title = @"";
    } else {
        btn.title = rotOn ? @"⟳" : @"🔒";
    }
    NSString *alsDesc = s.nativeAlsEnabled ? @"原生开" : (atomic_load(&gEnableAppAls) ? @"App 60Hz" : @"关");
    btn.toolTip = [NSString stringWithFormat:@"MegaBook Sensors (自动旋转:%@ · 自动亮度:%@)",
                   rotOn ? @"开" : @"关", alsDesc];
}

- (void)refreshMenuUI {
    SensorSnapshot s;
    pthread_mutex_lock(&gSnapLock);
    s = gSnap;
    pthread_mutex_unlock(&gSnapLock);

    int rotOn = atomic_load(&gEnableRotate);
    int appAlsOn = atomic_load(&gEnableAppAls);

    int touchEn = 0;
    size_t tsz = sizeof(touchEn);
    int hasTouch = (sysctlbyname("debug.lnltouch.enabled", &touchEn, &tsz, NULL, 0) == 0);

    if (s.kextOnline) {
        self.statusHeaderItem.title = [NSString stringWithFormat:@"MegaBook 14 · 运行正常%@",
                                       s.alsRamping ? @"（调光中）" : @""];
        self.sensorMetricsItem.title = [NSString stringWithFormat:@"方向 %d°   ·   光线 %.1f lux   ·   亮度 %d%%",
                                        s.curDeg, s.lux, (int)lroundf(s.brightness * 100.0f)];
        NSString *alsLabel = s.nativeAlsEnabled ? @"系统原生"
                           : (appAlsOn ? [NSString stringWithFormat:@"App 60Hz (%.2fx)", s.userScale] : @"手动");
        NSString *touchLabel = hasTouch ? (touchEn ? @"开" : @"关") : @"未加载";
        self.accelDetailItem.title = [NSString stringWithFormat:@"调光: %@   ·   触摸屏: %@", alsLabel, touchLabel];
    } else {
        self.statusHeaderItem.title = @"MegaBook 14 · 未检测到传感器驱动";
        self.sensorMetricsItem.title = @"请确认 LnlI2CSensors.kext 已加载";
        self.accelDetailItem.title = @"";
    }

    self.autoRotateItem.state = rotOn ? NSControlStateValueOn : NSControlStateValueOff;
    if (s.nativeAlsAvailable) {
        self.autoAlsItem.title = @"自动调节亮度（系统原生）";
        self.autoAlsItem.state = s.nativeAlsEnabled ? NSControlStateValueOn : NSControlStateValueOff;
    } else {
        self.autoAlsItem.title = @"自动调节亮度 (App 60Hz)";
        self.autoAlsItem.state = appAlsOn ? NSControlStateValueOn : NSControlStateValueOff;
    }
    self.appAlsItem.state = appAlsOn ? NSControlStateValueOn : NSControlStateValueOff;

    if (hasTouch) {
        self.touchEnableItem.hidden = NO;
        self.touchEnableItem.state = touchEn ? NSControlStateValueOn : NSControlStateValueOff;
    } else {
        self.touchEnableItem.hidden = YES;
    }

    int mt2En = 0;
    size_t msz = sizeof(mt2En);
    if (sysctlbyname("debug.lnltouch.mt2", &mt2En, &msz, NULL, 0) == 0) {
        self.touchMt2Item.hidden = NO;
        self.touchMt2Item.state = mt2En ? NSControlStateValueOn : NSControlStateValueOff;
    } else {
        self.touchMt2Item.hidden = YES;
    }

    int scroll1f = 0;
    size_t ssz = sizeof(scroll1f);
    if (sysctlbyname("debug.lnltouch.one_finger_scroll", &scroll1f, &ssz, NULL, 0) == 0) {
        self.touchOneFingerScrollItem.hidden = NO;
        self.touchOneFingerScrollItem.state = scroll1f ? NSControlStateValueOn : NSControlStateValueOff;
    } else {
        self.touchOneFingerScrollItem.hidden = YES;
    }

    self.rot0Item.state   = (s.curDeg == 0)   ? NSControlStateValueOn : NSControlStateValueOff;
    self.rot90Item.state  = (s.curDeg == 90)  ? NSControlStateValueOn : NSControlStateValueOff;
    self.rot180Item.state = (s.curDeg == 180) ? NSControlStateValueOn : NSControlStateValueOff;
    self.rot270Item.state = (s.curDeg == 270) ? NSControlStateValueOn : NSControlStateValueOff;

    self.swapPortraitItem.state = atomic_load(&gSwapPortrait) ? NSControlStateValueOn : NSControlStateValueOff;
    self.launchAtLoginItem.state = isLaunchAgentEnabled() ? NSControlStateValueOn : NSControlStateValueOff;
    [self updateStatusIcon];
}

- (void)buildMenu {
    self.menu = [[NSMenu alloc] initWithTitle:@"MegaBook Sensors"];
    self.menu.delegate = self;

    self.statusHeaderItem = [[NSMenuItem alloc] initWithTitle:@"MegaBook 传感器" action:nil keyEquivalent:@""];
    self.statusHeaderItem.enabled = NO;
    [self.menu addItem:self.statusHeaderItem];

    self.sensorMetricsItem = [[NSMenuItem alloc] initWithTitle:@"读取中..." action:nil keyEquivalent:@""];
    self.sensorMetricsItem.enabled = NO;
    [self.menu addItem:self.sensorMetricsItem];

    self.accelDetailItem = [[NSMenuItem alloc] initWithTitle:@"" action:nil keyEquivalent:@""];
    self.accelDetailItem.enabled = NO;
    [self.menu addItem:self.accelDetailItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    self.autoRotateItem = [[NSMenuItem alloc] initWithTitle:@"自动旋转屏幕" action:@selector(toggleAutoRotate:) keyEquivalent:@"r"];
    self.autoRotateItem.target = self;
    [self.menu addItem:self.autoRotateItem];

    self.autoAlsItem = [[NSMenuItem alloc] initWithTitle:@"自动调节亮度" action:@selector(toggleAutoAls:) keyEquivalent:@"b"];
    self.autoAlsItem.target = self;
    [self.menu addItem:self.autoAlsItem];

    self.touchEnableItem = [[NSMenuItem alloc] initWithTitle:@"启用触摸屏" action:@selector(toggleTouch:) keyEquivalent:@"t"];
    self.touchEnableItem.target = self;
    [self.menu addItem:self.touchEnableItem];

    self.touchOneFingerScrollItem = [[NSMenuItem alloc] initWithTitle:@"单指滑动滚动（iPad 模式）" action:@selector(toggleTouchOneFingerScroll:) keyEquivalent:@""];
    self.touchOneFingerScrollItem.target = self;
    [self.menu addItem:self.touchOneFingerScrollItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    NSMenuItem *rotHeader = [[NSMenuItem alloc] initWithTitle:@"手动方向（点击后将锁定方向）" action:nil keyEquivalent:@""];
    rotHeader.enabled = NO;
    [self.menu addItem:rotHeader];

    self.rot0Item = [[NSMenuItem alloc] initWithTitle:@"标准横屏 (0°)" action:@selector(selectManualRotation:) keyEquivalent:@"0"];
    self.rot0Item.tag = 0; self.rot0Item.target = self;
    [self.menu addItem:self.rot0Item];

    self.rot90Item = [[NSMenuItem alloc] initWithTitle:@"竖屏 (90°)" action:@selector(selectManualRotation:) keyEquivalent:@"9"];
    self.rot90Item.tag = 90; self.rot90Item.target = self;
    [self.menu addItem:self.rot90Item];

    self.rot180Item = [[NSMenuItem alloc] initWithTitle:@"倒置横屏 (180°)" action:@selector(selectManualRotation:) keyEquivalent:@""];
    self.rot180Item.tag = 180; self.rot180Item.target = self;
    [self.menu addItem:self.rot180Item];

    self.rot270Item = [[NSMenuItem alloc] initWithTitle:@"竖屏 (270°)" action:@selector(selectManualRotation:) keyEquivalent:@""];
    self.rot270Item.tag = 270; self.rot270Item.target = self;
    [self.menu addItem:self.rot270Item];

    [self.menu addItem:[NSMenuItem separatorItem]];

    NSMenuItem *advItem = [[NSMenuItem alloc] initWithTitle:@"高级选项" action:nil keyEquivalent:@""];
    NSMenu *advMenu = [[NSMenu alloc] initWithTitle:@"高级选项"];

    self.swapPortraitItem = [[NSMenuItem alloc] initWithTitle:@"交换左右竖屏 (90° ↔ 270°)" action:@selector(toggleSwapPortrait:) keyEquivalent:@""];
    self.swapPortraitItem.target = self;
    [advMenu addItem:self.swapPortraitItem];

    self.touchMt2Item = [[NSMenuItem alloc] initWithTitle:@"触摸屏原生触控板多指手势 (MT2)" action:@selector(toggleTouchMt2:) keyEquivalent:@""];
    self.touchMt2Item.target = self;
    [advMenu addItem:self.touchMt2Item];

    self.appAlsItem = [[NSMenuItem alloc] initWithTitle:@"使用 App 60Hz 快速调光（替代系统原生）" action:@selector(toggleAppAls:) keyEquivalent:@""];
    self.appAlsItem.target = self;
    [advMenu addItem:self.appAlsItem];

    NSMenuItem *resetScaleItem = [[NSMenuItem alloc] initWithTitle:@"重置 App 调光偏好 (1.0x)" action:@selector(resetBrightnessScale:) keyEquivalent:@""];
    resetScaleItem.target = self;
    [advMenu addItem:resetScaleItem];

    NSMenuItem *infoItem = [[NSMenuItem alloc] initWithTitle:@"查看驱动状态详情..." action:@selector(showDriverInfo:) keyEquivalent:@""];
    infoItem.target = self;
    [advMenu addItem:infoItem];

    advItem.submenu = advMenu;
    [self.menu addItem:advItem];

    self.launchAtLoginItem = [[NSMenuItem alloc] initWithTitle:@"开机自动启动" action:@selector(toggleLaunchAtLogin:) keyEquivalent:@""];
    self.launchAtLoginItem.target = self;
    [self.menu addItem:self.launchAtLoginItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    NSMenuItem *quitItem = [[NSMenuItem alloc] initWithTitle:@"退出 MegaBook Sensors" action:@selector(terminate:) keyEquivalent:@"q"];
    quitItem.target = NSApp;
    [self.menu addItem:quitItem];
}

// ---- Actions ----
- (void)toggleAutoRotate:(id)sender {
    (void)sender;
    int next = atomic_load(&gEnableRotate) ? 0 : 1;
    atomic_store(&gEnableRotate, next);
    setFlagFile(@"rotate.lock", next == 0);
    [self refreshMenuUI];
}

static void setNativeAlcEnabled(bool enable) {
    void *ds = dlopen("/System/Library/PrivateFrameworks/DisplayServices.framework/DisplayServices", RTLD_LAZY);
    if (!ds) return;
    DisplayServicesEnableALCFn fn = (DisplayServicesEnableALCFn)dlsym(ds, "DisplayServicesEnableAmbientLightCompensation");
    if (fn) fn(findBuiltinDisplay(), enable);
    dlclose(ds);
}

- (void)toggleAutoAls:(id)sender {
    (void)sender;
    SensorSnapshot s;
    pthread_mutex_lock(&gSnapLock);
    s = gSnap;
    pthread_mutex_unlock(&gSnapLock);
    if (s.nativeAlsAvailable) {
        bool next = !s.nativeAlsEnabled;
        if (next) {
            atomic_store(&gEnableAppAls, 0);
            setFlagFile(@"app_als.on", NO);
        }
        setNativeAlcEnabled(next);
        pthread_mutex_lock(&gSnapLock);
        gSnap.nativeAlsEnabled = next ? 1 : 0;
        pthread_mutex_unlock(&gSnapLock);
    } else {
        int next = atomic_load(&gEnableAppAls) ? 0 : 1;
        atomic_store(&gEnableAppAls, next);
        setFlagFile(@"app_als.on", next == 1);
    }
    [self refreshMenuUI];
}

- (void)toggleAppAls:(id)sender {
    (void)sender;
    int next = atomic_load(&gEnableAppAls) ? 0 : 1;
    if (next) {
        // Mutually exclusive with native macOS auto-brightness
        setNativeAlcEnabled(false);
        pthread_mutex_lock(&gSnapLock);
        gSnap.nativeAlsEnabled = 0;
        pthread_mutex_unlock(&gSnapLock);
    }
    atomic_store(&gEnableAppAls, next);
    setFlagFile(@"app_als.on", next == 1);
    [self refreshMenuUI];
}

- (void)toggleTouch:(id)sender {
    (void)sender;
    int cur = 1;
    size_t sz = sizeof(cur);
    if (sysctlbyname("debug.lnltouch.enabled", &cur, &sz, NULL, 0) == 0) {
        int next = cur ? 0 : 1;
        sysctlbyname("debug.lnltouch.enabled", NULL, NULL, &next, sizeof(next));
    }
    [self refreshMenuUI];
}

- (void)toggleTouchMt2:(id)sender {
    (void)sender;
    int cur = 1;
    size_t sz = sizeof(cur);
    if (sysctlbyname("debug.lnltouch.mt2", &cur, &sz, NULL, 0) == 0) {
        int next = cur ? 0 : 1;
        sysctlbyname("debug.lnltouch.mt2", NULL, NULL, &next, sizeof(next));
    }
    [self refreshMenuUI];
}

- (void)toggleTouchOneFingerScroll:(id)sender {
    (void)sender;
    int cur = 1;
    size_t sz = sizeof(cur);
    if (sysctlbyname("debug.lnltouch.one_finger_scroll", &cur, &sz, NULL, 0) == 0) {
        int next = cur ? 0 : 1;
        sysctlbyname("debug.lnltouch.one_finger_scroll", NULL, NULL, &next, sizeof(next));
    }
    [self refreshMenuUI];
}

- (void)selectManualRotation:(NSMenuItem *)sender {
    int deg = (int)sender.tag;
    // Lock auto-rotation so gravity won't immediately snap the screen back
    atomic_store(&gEnableRotate, 0);
    setFlagFile(@"rotate.lock", YES);
    atomic_store(&gManualDegReq, deg);
    [self refreshMenuUI];
}

- (void)toggleSwapPortrait:(id)sender {
    (void)sender;
    int next = atomic_load(&gSwapPortrait) ? 0 : 1;
    atomic_store(&gSwapPortrait, next);
    setFlagFile(@"swap_portrait", next == 1);
    [self refreshMenuUI];
}

- (void)resetBrightnessScale:(id)sender {
    (void)sender;
    atomic_store(&gResetScaleReq, 1);
}

- (void)toggleLaunchAtLogin:(id)sender {
    (void)sender;
    setLaunchAgentEnabled(!isLaunchAgentEnabled());
    [self refreshMenuUI];
}

static int parseUintAfter(const char *hay, const char *needle, unsigned int *out) {
    if (!hay || !needle || !out) return 0;
    const char *p = strstr(hay, needle);
    if (!p) return 0;
    p += strlen(needle);
    return sscanf(p, "%u", out) == 1;
}

static int parsePairAfter(const char *hay, const char *needle, unsigned int *a, unsigned int *b) {
    if (!hay || !needle || !a || !b) return 0;
    const char *p = strstr(hay, needle);
    if (!p) return 0;
    p += strlen(needle);
    return sscanf(p, "%u/%u", a, b) == 2;
}

- (void)showDriverInfo:(id)sender {
    (void)sender;
    SensorSnapshot s;
    pthread_mutex_lock(&gSnapLock);
    s = gSnap;
    pthread_mutex_unlock(&gSnapLock);

    char sensInfo[512] = "";
    char touchInfo[512] = "";
    char blInfo[512] = "";
    int hasSens  = (readSysctlStr("debug.lnlsensors.info", sensInfo, sizeof(sensInfo)) == 0);
    int hasTouch = (readSysctlStr("debug.lnltouch.info", touchInfo, sizeof(touchInfo)) == 0);
    int hasBl    = (readSysctlStr("debug.intelxefb_blinfo", blInfo, sizeof(blInfo)) == 0);

    NSMutableArray<NSString *> *lines = [NSMutableArray array];

    // 1. Accelerometer & ALS (LnlI2CSensors)
    if (hasSens) {
        unsigned int accOk = 0, alsOk = 0, vsmc = 0, nub = 0, suspS = 0, resS = 0;
        unsigned int accErr = 0, alsErr = 0, accSeq = 0, alsSeq = 0;
        parseUintAfter(sensInfo, "accel=", &accOk);
        parseUintAfter(sensInfo, "als=", &alsOk);
        parseUintAfter(sensInfo, "vsmc=", &vsmc);
        parseUintAfter(sensInfo, "nub=", &nub);
        parsePairAfter(sensInfo, "susp=", &suspS, &resS);
        const char *accPart = strstr(sensInfo, "accel=");
        const char *alsPart = strstr(sensInfo, "als=");
        if (accPart) { parseUintAfter(accPart, "seq=", &accSeq); parseUintAfter(accPart, "err=", &accErr); }
        if (alsPart) { parseUintAfter(alsPart, "seq=", &alsSeq); parseUintAfter(alsPart, "err=", &alsErr); }

        [lines addObject:[NSString stringWithFormat:@"【重力传感器】 %@ · Bosch BMI323",
                          accOk ? @"✓ 正常" : @"✗ 未就绪"]];
        [lines addObject:[NSString stringWithFormat:@"    屏幕方向 %d° · 重力 (%d, %d, %d) mg · 异常 %u 次",
                          s.curDeg, s.ax, s.ay, s.az, accErr]];

        NSString *alsMode = s.nativeAlsEnabled ? @"系统原生自动亮度"
                          : (atomic_load(&gEnableAppAls) ? @"App 60Hz 快速调光" : @"手动亮度");
        [lines addObject:[NSString stringWithFormat:@"【光线传感器】 %@ · CM3218（%@）",
                          alsOk ? @"✓ 正常" : @"✗ 未就绪", (vsmc && nub) ? @"已接入系统原生" : @"独立模式"]];
        [lines addObject:[NSString stringWithFormat:@"    当前光线 %.1f lux · 调光模式: %@ · 异常 %u 次",
                          s.lux, alsMode, alsErr]];
        [lines addObject:[NSString stringWithFormat:@"    休眠 / 唤醒: %u / %u 次", suspS, resS]];
    } else {
        [lines addObject:@"【重力 / 光线传感器】 ✗ 驱动未加载 (LnlI2CSensors.kext)"];
    }

    // 2. Touchscreen (LnlI2CTouch)
    if (hasTouch) {
        unsigned int tOk = 0, hidOk = 0, pkt = 0, tErr = 0, tRot = 0, suspT = 0, resT = 0;
        unsigned int mt2En = 0, voodooOk = 0, mt2Cnt = 0, scroll1f = 0;
        parseUintAfter(touchInfo, "touch=", &tOk);
        parseUintAfter(touchInfo, "hid=", &hidOk);
        parseUintAfter(touchInfo, "pkt=", &pkt);
        parseUintAfter(touchInfo, "err=", &tErr);
        parseUintAfter(touchInfo, "rot=", &tRot);
        parsePairAfter(touchInfo, "susp=", &suspT, &resT);
        const int hasMt2Info = parseUintAfter(touchInfo, "mt2=", &mt2En);
        const int has1fInfo = parseUintAfter(touchInfo, "1fscroll=", &scroll1f);
        if (hasMt2Info) {
            parseUintAfter(touchInfo, "voodoo=", &voodooOk);
            const char *mt2Part = strstr(touchInfo, "mt2=");
            if (mt2Part) parseUintAfter(mt2Part, "cnt=", &mt2Cnt);
        }
        int touchEn = 1;
        size_t tsz = sizeof(touchEn);
        (void)sysctlbyname("debug.lnltouch.enabled", &touchEn, &tsz, NULL, 0);

        NSString *tState = (!tOk || !hidOk) ? @"✗ 未就绪" : (touchEn ? @"✓ 正常（已启用）" : @"⏸ 已停用");
        NSString *mt2Str = !hasMt2Info ? @"基础双指滚动"
                         : (mt2En && voodooOk ? [NSString stringWithFormat:@"原生 MT2 已接入 (%u 帧)", mt2Cnt]
                                              : (mt2En ? @"等待 VoodooInput" : @"基础双指滚动（已手动关闭 MT2）"));
        NSString *modeStr = has1fInfo ? (scroll1f ? @"iPad 单指滚动" : @"鼠标单指拖拽") : @"鼠标单指拖拽";
        [lines addObject:[NSString stringWithFormat:@"【触摸屏与触控笔】 %@ · Goodix GXTP7386", tState]];
        [lines addObject:[NSString stringWithFormat:@"    手势: %@ · 单指模式: %@ · 坐标 %u°", mt2Str, modeStr, tRot]];
        [lines addObject:[NSString stringWithFormat:@"    触控包 %u · 休眠/唤醒 %u/%u · 异常 %u 次",
                          pkt, suspT, resT, tErr]];
    } else {
        [lines addObject:@"【触摸屏与触控笔】 ✗ 驱动未加载 (LnlI2CTouch.kext)"];
    }

    // 3. Built-in OLED Backlight (IntelXeFB)
    if (hasBl) {
        unsigned int hw = 0, hwMin = 0, hwMax = 0, blErr = 0;
        const char *hwP = strstr(blInfo, "hw ");
        if (hwP) sscanf(hwP, "hw %u (%u..%u)", &hw, &hwMin, &hwMax);
        parseUintAfter(blInfo, "errors ", &blErr);
        [lines addObject:[NSString stringWithFormat:@"【内建屏背光】 ✓ 正常 · OLED AUX Nits (%u–%u nits)", hwMin, hwMax]];
        [lines addObject:[NSString stringWithFormat:@"    当前亮度 %d%%（约 %u nits） · 异常 %u 次",
                          (int)lroundf(s.brightness * 100.0f), hw, blErr]];
    }

    NSAlert *alert = [[NSAlert alloc] init];
    alert.messageText = @"MegaBook 14 硬件与驱动状态";
    alert.informativeText = [lines componentsJoinedByString:@"\n"];
    [alert addButtonWithTitle:@"好"];
    [alert addButtonWithTitle:@"复制原始调试信息"];
    [NSApp activateIgnoringOtherApps:YES];
    NSModalResponse resp = [alert runModal];
    if (resp == NSAlertSecondButtonReturn) {
        NSString *raw = [NSString stringWithFormat:@"lnlsensors: %s\nlnltouch: %s\nintelxefb_bl: %s",
                         hasSens ? sensInfo : "(not loaded)",
                         hasTouch ? touchInfo : "(not loaded)",
                         hasBl ? blInfo : "(not loaded)"];
        NSPasteboard *pb = [NSPasteboard generalPasteboard];
        [pb clearContents];
        [pb setString:raw forType:NSPasteboardTypeString];
    }
}

// ---- NSMenuDelegate ----
- (void)menuWillOpen:(NSMenu *)menu {
    (void)menu;
    [self refreshMenuUI];
    [self.menuTimer invalidate];
    self.menuTimer = [NSTimer timerWithTimeInterval:0.35
                                             target:self
                                           selector:@selector(refreshMenuUI)
                                           userInfo:nil
                                            repeats:YES];
    [[NSRunLoop mainRunLoop] addTimer:self.menuTimer forMode:NSEventTrackingRunLoopMode];
}

- (void)menuDidClose:(NSMenu *)menu {
    (void)menu;
    [self.menuTimer invalidate];
    self.menuTimer = nil;
}

// ---- NSApplicationDelegate ----
- (void)applicationDidFinishLaunching:(NSNotification *)notification {
    (void)notification;

    // Single-instance guard
    NSArray<NSRunningApplication *> *running = [NSRunningApplication runningApplicationsWithBundleIdentifier:kBundleID];
    if (running.count > 1) {
        [NSApp terminate:nil];
        return;
    }

    [self loadInitialFlags];
    self.statusItem = [[NSStatusBar systemStatusBar] statusItemWithLength:NSVariableStatusItemLength];
    [self buildMenu];
    self.statusItem.menu = self.menu;
    [self updateStatusIcon];

    if (pthread_create(&_engineThread, NULL, sensorEngineThread, NULL) == 0) {
        self.engineStarted = YES;
    }
}

- (void)applicationWillTerminate:(NSNotification *)notification {
    (void)notification;
    atomic_store(&gRunning, 0);
    if (self.engineStarted) {
        pthread_join(_engineThread, NULL);
        self.engineStarted = NO;
    }
}

@end

int main(int argc, const char *argv[]) {
    (void)argc; (void)argv;
    @autoreleasepool {
        NSApplication *app = [NSApplication sharedApplication];
        [app setActivationPolicy:NSApplicationActivationPolicyAccessory];
        AppDelegate *delegate = [[AppDelegate alloc] init];
        app.delegate = delegate;
        [app run];
    }
    return 0;
}
