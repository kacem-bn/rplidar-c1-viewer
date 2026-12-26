// Draws the app icon (a radar-style scan) and writes an .iconset folder. Used by build.sh.
#import <Cocoa/Cocoa.h>
#include <initializer_list>
static void draw(double S) {
    double k = S / 1024;
    NSBezierPath *tile = [NSBezierPath bezierPathWithRoundedRect:NSMakeRect(100 * k, 100 * k, 824 * k, 824 * k) xRadius:185 * k yRadius:185 * k];
    [[[NSGradient alloc] initWithStartingColor:[NSColor colorWithSRGBRed:.05 green:.07 blue:.11 alpha:1]
                                   endingColor:[NSColor colorWithSRGBRed:.13 green:.19 blue:.28 alpha:1]] drawInBezierPath:tile angle:90];
    NSPoint c = NSMakePoint(512 * k, 512 * k);
    for (int i = 1; i <= 3; i++) {
        double r = 110 * i * k;
        NSBezierPath *p = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - r, c.y - r, 2 * r, 2 * r)];
        p.lineWidth = MAX(10 * k, 0.6);
        [[NSColor colorWithSRGBRed:.55 green:.68 blue:.80 alpha:.45] setStroke];
        [p stroke];
    }
    // Walls of a room as scan points, coloured near (orange) to far (blue) like the viewer.
    double dot = S < 64 ? 74 * k : 44 * k;
    int step = S < 64 ? 20 : 11;
    for (int d = 0; d < 360; d += step) {
        if (d > 285 && d < 325) continue;  // a doorway
        double a = d * M_PI / 180, x = sin(a), y = cos(a);
        double r = MIN((x > 0 ? 300 : 230) / MAX(fabs(x), 1e-6), (y > 0 ? 290 : 190) / MAX(fabs(y), 1e-6));
        double f = MIN(1, MAX(0, (r - 190) / 210));
        [[NSColor colorWithHue:.07 + .50 * f saturation:.80 brightness:1 alpha:1] setFill];
        [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x + r * k * x - dot / 2, c.y + r * k * y - dot / 2, dot, dot)] fill];
    }
    [NSColor.whiteColor setFill];
    double q = 78 * k;
    [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - q / 2, c.y - q / 2, q, q)] fill];
}
int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc < 2) return 2;
        NSString *dir = @(argv[1]);
        [NSFileManager.defaultManager createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
        for (int pt : {16, 32, 128, 256, 512}) for (int x : {1, 2}) {
            int px = pt * x;
            NSBitmapImageRep *r = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:NULL pixelsWide:px pixelsHigh:px bitsPerSample:8
                samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
            [NSGraphicsContext saveGraphicsState];
            NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithBitmapImageRep:r];
            draw(px);
            [NSGraphicsContext restoreGraphicsState];
            NSString *f = [NSString stringWithFormat:@"icon_%dx%d%@.png", pt, pt, x == 2 ? @"@2x" : @""];
            if (![[r representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:[dir stringByAppendingPathComponent:f] atomically:YES]) return 1;
        }
    }
    return 0;
}
