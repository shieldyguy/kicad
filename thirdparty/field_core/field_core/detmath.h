// detmath.h: the transcendental functions the planner uses, written out in plain double arithmetic so that a
// native build and a wasm build give the same bits (the platforms' libm differ; sqrt, +, -, *, / do not, given
// -ffp-contract=off).  Kernels and coefficients are fdlibm's (sin, cos, atan); accuracy about 1 ulp, far
// below anything the planner can see.  Only arguments the planner produces are handled well: |x| < 1e5.
#pragma once
#include <cmath>
#include <cstdint>

namespace dm {

constexpr double PI = 3.14159265358979311600e+00;
constexpr double TWO_PI = 6.28318530717958623200e+00;
constexpr double HALF_PI = 1.57079632679489655800e+00;

inline double ksin(double x) {
    const double S1 = -1.66666666666666324348e-01, S2 = 8.33333333332248946124e-03, S3 = -1.98412698298579493134e-04,
                 S4 = 2.75573137070700676789e-06, S5 = -2.50507602534068634195e-08, S6 = 1.58969099521155010221e-10;
    double z = x * x, v = z * x;
    double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    return x + v * (S1 + z * r);
}
inline double kcos(double x) {
    const double C1 = 4.16666666666666019037e-02, C2 = -1.38888888888741095749e-03, C3 = 2.48015872894767294178e-05,
                 C4 = -2.75573143513906633035e-07, C5 = 2.08757232129817482790e-09, C6 = -1.13596475577881948265e-11;
    double z = x * x;
    double r = z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
    double hz = 0.5 * z, w = 1.0 - hz;
    return w + (((1.0 - w) - hz) + z * r);
}
// x = n * pi/2 + r, |r| <= pi/4 (Cody-Waite, three parts)
inline double reduce(double x, int &n) {
    const double P1 = 1.57079632673412561417e+00, P2 = 6.07710050630396597660e-11, P3 = 2.02226624879595063154e-21;
    double k = std::nearbyint(x * 6.36619772367581382433e-01);
    n = (int)(((long long)k) & 3);
    return ((x - k * P1) - k * P2) - k * P3;
}
inline double sin(double x) {
    if (std::fabs(x) < 7.85398163397448278999e-01) return ksin(x);
    int n; double r = reduce(x, n);
    switch (n) { case 0: return ksin(r); case 1: return kcos(r); case 2: return -ksin(r); default: return -kcos(r); }
}
inline double cos(double x) {
    if (std::fabs(x) < 7.85398163397448278999e-01) return kcos(x);
    int n; double r = reduce(x, n);
    switch (n) { case 0: return kcos(r); case 1: return -ksin(r); case 2: return -kcos(r); default: return ksin(r); }
}
inline double tan(double x) { return sin(x) / cos(x); }

inline double atan(double x) {
    static const double atanhi[] = {4.63647609000806093515e-01, 7.85398163397448278999e-01, 9.82793723247329054082e-01, 1.57079632679489655800e+00};
    static const double atanlo[] = {2.26987774529616870924e-17, 3.06161699786838301793e-17, 1.39033110312309984516e-17, 6.12323399573676603587e-17};
    static const double aT[] = {3.33333333333329318027e-01, -1.99999999998764832476e-01, 1.42857142725034663711e-01,
                                -1.11111104054623557880e-01, 9.09088713343650656196e-02, -7.69187620504482999495e-02,
                                6.66107313738753120669e-02, -5.83357013379057348645e-02, 4.97687799461593236017e-02,
                                -3.65315727442169155270e-02, 1.62858201153657823623e-02};
    if (std::isnan(x)) return x;
    double sg = x < 0 ? -1.0 : 1.0; x = std::fabs(x);
    if (x > 1e17) return sg * HALF_PI;
    int id;
    if (x < 0.4375) {
        if (x < 1e-9) return sg * x;
        id = -1;
    } else if (x < 1.1875) {
        if (x < 0.6875) { id = 0; x = (2.0 * x - 1.0) / (2.0 + x); }
        else { id = 1; x = (x - 1.0) / (x + 1.0); }
    } else if (x < 2.4375) { id = 2; x = (x - 1.5) / (1.0 + 1.5 * x); }
    else { id = 3; x = -1.0 / x; }
    double z = x * x, w = z * z;
    double s1 = z * (aT[0] + w * (aT[2] + w * (aT[4] + w * (aT[6] + w * (aT[8] + w * aT[10])))));
    double s2 = w * (aT[1] + w * (aT[3] + w * (aT[5] + w * (aT[7] + w * aT[9]))));
    if (id < 0) return sg * (x - x * (s1 + s2));
    double r = atanhi[id] - ((x * (s1 + s2) - atanlo[id]) - x);
    return sg * r;
}
inline double atan2(double y, double x) {
    if (x == 0.0 && y == 0.0) return std::signbit(x) ? (std::signbit(y) ? -PI : PI) : (std::signbit(y) ? -0.0 : 0.0);
    if (x == 0.0) return y > 0 ? HALF_PI : -HALF_PI;
    double ax = std::fabs(x), ay = std::fabs(y), a;
    if (ay <= ax) a = atan(ay / ax);
    else a = HALF_PI - atan(ax / ay);
    if (x < 0) a = PI - a;
    return y < 0 || (y == 0.0 && std::signbit(y)) ? -a : a;
}
inline double acos(double x) {
    if (x >= 1.0) return 0.0;
    if (x <= -1.0) return PI;
    return atan2(std::sqrt((1.0 - x) * (1.0 + x)), x);
}
inline double hypot(double x, double y) { return std::sqrt(x * x + y * y); }
inline double radians(double d) { return d * (PI / 180.0); }
inline double degrees(double r) { return r * (180.0 / PI); }
// Python's round() for floats: to nearest, ties to even
inline double pyround(double x) { return std::nearbyint(x); }
// Python's x % m for a positive m
inline double pymod(double x, double m) { double r = std::fmod(x, m); if (r < 0) r += m; if (r >= m) r -= m; return r; }

}  // namespace dm
