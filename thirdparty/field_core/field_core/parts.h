// parts.h: pieces of the planner exposed for the unit tests.
#pragma once
#include <vector>
#include "geom.h"

namespace fp {
// every interior corner of a polyline rounded with radius R or the largest that fits (the first keep0 of the
// first segment left straight); rmin: the smallest radius used, -1 when none
Path fillet(const std::vector<V> &pts, double R, double keep0, double &rmin);
// corners between two lines of a path rounded, arcs kept
Path fillet_path(const Path &in, double R, double &rmin);
// positions as near p (sorted) as possible with neighbours at least s apart (least squares): a fan's channels
std::vector<double> isotonic_spread(const std::vector<double> &p, double s);
}  // namespace fp
