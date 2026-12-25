// Prints a Mandelbrot set using 32-bit fixed-point maths (the M3 has no FPU).
#include "startup.h"

int main(void) {
    const int32_t one = 1 << 24;
    static char row[80];
    for (int y = -13; y <= 13; y++) {
        for (int x = 0; x < 78; x++) {
            const int32_t cr = (x - 54) * (one / 27), ci = y * (one / 11);
            int32_t zr = 0, zi = 0;
            int n = 0;
            while (n < 160) {
                const int32_t r2 = (int32_t)(((int64_t)zr * zr) >> 24), i2 = (int32_t)(((int64_t)zi * zi) >> 24);
                if (r2 + i2 > 4 * one) break;
                zi = (int32_t)(((int64_t)zr * zi) >> 23) + ci;
                zr = r2 - i2 + cr;
                n++;
            }
            row[x] = n == 160 ? '@' : " .:-=+*#%"[n % 9];
        }
        row[78] = '\n';
        put(row);
    }
    return 0;
}
