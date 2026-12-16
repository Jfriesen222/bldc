// SPDX-License-Identifier: GPL-3.0-or-later
// Two-dimensional offline field solver. Uses the sparse solver in macOS Accelerate.
#pragma once
#include <Accelerate/Accelerate.h>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <vector>
using namespace std;

constexpr double Pi = M_PI, mu0 = 4e-7 * Pi, mm = .001;
struct Vec {
	double x, y;
	Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
	Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
	Vec operator*(double s) const { return {x * s, y * s}; }
	double dot(Vec b) const { return x * b.x + y * b.y; }
	double cross(Vec b) const { return x * b.y - y * b.x; }
};
static Vec unit(double a) { return {cos(a), sin(a)}; }

// One repeating sector of an integer-slot or fractional-slot winding.
// Radii in mm, angular pitch measured in sectors of one mechanical turn.
struct Topology {
	int slots, poles, sectors, nodesPerRing;
	bool innerRotor;
	int rotorOffset = 0; // Pitch origin in units of the coarsest ring
	bool mirrorTies = true;
};
