// SPDX-License-Identifier: GPL-3.0-or-later
#include "hfi_calibration.h"
#include <stddef.h>
#include "utils_math.h"
#include "hfi_math.h"

// Sweeps averaged in each scan of the commissioning.
#define CAL_SWEEPS 24
// The rotor is pulled to this angle from the line of the first scan,
// far from the dead point on either pole.
#define CAL_TURN 1.05f
// The current that pulls it rises and falls in CAL_RAMP seconds, and
// stays until the estimator has seen the rotor within CAL_QUIET for
// CAL_WAIT seconds, CAL_HOLD seconds at the most. Without the current a
// detent can take the rotor elsewhere. The estimator of a motor with
// CAL_STRONG saliency follows it there until it is as quiet again,
// CAL_SETTLE seconds at the most. With less saliency the estimator
// follows the current more than the rotor, and would see a rotor that is
// stuck come and go.
#define CAL_ALIGN_CURRENT .30f
#define CAL_RAMP .12f
#define CAL_HOLD 1.f
#define CAL_SETTLE .5f
#define CAL_QUIET .05f
#define CAL_WAIT .1f
// A free rotor swings about the current. The current turns against
// that by CAL_LEAD times what the rotor is ahead of its angle
// CAL_AGO seconds ago, CAL_BAND at the most.
#define CAL_AGO .005f
#define CAL_LEAD 6.f
#define CAL_BAND .5f
// The second scan must find the rotor this near to where it was pulled,
// after this many tries at the most.
#define CAL_ALIGNED .40f
#define CAL_TRIES 3
// Friction or reluctance holds a rotor no further than this behind the
// current. A line of largest response further away is not at the pole.
#define CAL_BEHIND 1.2f
// The q current sweeps between the load current of either sign while
// the response is measured. It moves by this part of a step of the
// profile in each period, or as fast as the voltage moves it: the
// command waits while the current is further behind than CAL_LAG steps.
#define CAL_SLOPE .25f
#define CAL_LAG 1.5f
// The current turns after CAL_STAY periods within this part of a step
// from either end, or when it rose by less than CAL_STILL steps in as
// many periods, and after CAL_HELD periods at the latest.
#define CAL_NEAR .4f
#define CAL_STILL .1f
#define CAL_STAY 6
#define CAL_HELD (8 * CAL_STAY)
// Periods that are measured at the least, until the top of the profile
// has its steps, and the most that it may take.
#define CAL_PERIODS 1600
#define CAL_PERIODS_MAX 12000
// Periods for the current to fall at the end.
#define CAL_REST 12
// The response under load varies with the slots that the rotor faces.
// Measure with the rotor at up to this many angles, CAL_PLACE apart. Three
// angles a third of a sixth of a turn apart cancel the sixth and twelfth
// harmonic. A whole sixth more makes a rotor that did not follow show,
// and the angles so far then have to do.
#define CAL_PLACES 3
#define CAL_PLACE 1.3963f
// A later scan may be this far from where the rotor was pulled to.
#define CAL_PLACE_NEAR .87f
// Sum of squared flux steps that a point needs.
#define CAL_MIN_STEPS 400.f
// Saliency under load that needs no more d current, and the least
// saliency at rest that can be calibrated.
#define CAL_STRONG .3f
// With less saliency at rest the d current has to make it.
#define CAL_WEAKEST .004f
// A motor that keeps less saliency than this along its profile is tried
// with a least d current as well, which is there without load.
#define CAL_ENOUGH .08f

typedef struct {
	hfi_vec_t p, q, r; // Sums of d r, d conj(r) and r^2 over the flux steps r
	float w; // Sum of |r|^2
	float at; // The same sum times the current, in steps of the profile
} cal_bin_t;

// What the measurements give for each point of the profile: the turn of
// the axis between positive and negative q current, as a vector at four
// times its angle from the pole, the current that was reached and G2 / G0.
typedef struct {
	hfi_vec_t turn[HFI_SAT_POINTS];
	// G2 of both signs of q current as seen from the pole, which tells a
	// response along the pole from one across it.
	hfi_vec_t direct[HFI_SAT_POINTS];
	float at[HFI_SAT_POINTS], ratio[HFI_SAT_POINTS];
	int count;
} cal_turn_t;

// The response at each point of the profile, for either sign of q current.
typedef struct {
	float step, bias;
	float least; // d current that stays without q current
	cal_bin_t idle; // The response without q current
	float slope; // Steps of the profile in a period
	float volts;
	float ref, top; // Commanded q current and its turning point, in steps
	float was; // The q current some periods ago
	int way, rest, stay, held;
	int waves, periods; // Half waves, and the periods that they took
	bool last;
	cal_bin_t bin[2][HFI_SAT_POINTS];
} cal_load_t;

static hfi_drive_t scan_step(hfi_fixture_t *d, void *pattern, int k) {
	(void)pattern;
	(void)k;
	return (hfi_drive_t){.mode = d->state->status == HFI_ACQUIRING ? HFI_PROBE : HFI_END};
}

static bool scan(hfi_fixture_t *d) {
	hfi_sat_t *s = d->state;
	// Every scan finds the rotor the way the first one did.
	int8_t prefer = d->prefer;
	hfi_sat_init(s, d->cfg, (hfi_cal_t){0});
	s->prefer = prefer;
	s->raw = true;
	s->share = 1.f;
	s->sweeps = CAL_SWEEPS;
	return d->execute(d, scan_step, NULL) && s->status == HFI_TRACKING;
}

// Hold the angle of the estimator and turn the carrier through all
// directions instead.
static void turn_carrier(hfi_sat_t *s) {
	s->open = true;
	s->level = s->volts / s->amps_inv;
	s->wave = (hfi_vec_t){1.f, 0.f};
	s->skip = 3;
}

// A pull of the rotor to an angle.
typedef struct {
	float to, slow, mark;
	float held; // Where the estimator had the rotor under the current
	float slid; // How far the rotor went on without it
	bool blind; // The estimator does not see this rotor swing
	int periods, still, fall;
} cal_pull_t;

// Whether the rotor has stayed within CAL_QUIET for CAL_WAIT seconds.
static bool quiet(cal_pull_t *o, float dt) {
	float moved = o->slow - o->mark;
	utils_norm_angle_rad_call(&moved);
	if (fabsf(moved) > CAL_QUIET) {
		o->mark = o->slow;
		o->still = 0;
	}
	return ++o->still * dt > CAL_WAIT;
}

// Scan, then hold a current at the angle while the estimator follows the
// rotor. The current stays where it is whatever the estimator finds: its
// angle only turns the current against the swing of the rotor.
static hfi_drive_t pull_step(hfi_fixture_t *d, void *pattern, int k) {
	(void)k;
	cal_pull_t *o = pattern;
	hfi_sat_t *s = d->state;
	if (s->status != HFI_TRACKING) {
		return (hfi_drive_t){.mode = s->status == HFI_ACQUIRING ? HFI_PROBE : HFI_END};
	}
	float t = o->periods++ * d->cfg->dt;
	if (t == 0.f) {
		o->slow = o->mark = s->angle;
		if (o->blind) {
			// An angle that wanders would take the current with it
			// and throw the rotor about.
			turn_carrier(s);
		}
	}
	float ahead = s->angle - o->slow;
	utils_norm_angle_rad_call(&ahead);
	o->slow += d->cfg->dt * (1.f / CAL_AGO) * ahead;
	utils_norm_angle_rad_call(&o->slow);
	float level = t * (1.f / CAL_RAMP);
	if (o->fall) {
		level = 1.f - (o->periods - o->fall) * d->cfg->dt * (1.f / CAL_RAMP);
		if (level <= 0.f) {
			if (s->saliency < CAL_STRONG) {
				return (hfi_drive_t){.mode = HFI_END};
			}
			if (quiet(o, d->cfg->dt) || level < -CAL_SETTLE * (1.f / CAL_RAMP)) {
				o->slid = o->slow - o->held;
				utils_norm_angle_rad_call(&o->slid);
				return (hfi_drive_t){.mode = HFI_END};
			}
			level = 0.f;
		}
	} else if (level >= 1.f) {
		level = 1.f;
		if ((!o->blind && quiet(o, d->cfg->dt)) || t > CAL_RAMP + CAL_HOLD) {
			o->fall = o->periods;
			o->held = o->slow;
			o->still = 0;
		}
	}
	ahead *= CAL_LEAD;
	float at = o->to - s->angle - (ahead > CAL_BAND ? CAL_BAND : ahead < -CAL_BAND ? -CAL_BAND : ahead);
	level *= CAL_ALIGN_CURRENT * d->cfg->current;
	return (hfi_drive_t){.mode = HFI_PROBE, .id = level * cosf(at), .iq = level * sinf(at)};
}

// slid is how far the rotor went on once the current was gone.
static bool pull(hfi_fixture_t *d, float to, float *slid) {
	hfi_sat_t *s = d->state;
	cal_pull_t o = {.to = to};
	// The scan before this pull found the rotor by its pole vector. The
	// estimator would follow a line that is not the rotor.
	o.blind = s->polar;
	hfi_sat_init(s, d->cfg, (hfi_cal_t){0});
	s->raw = true;
	s->share = 1.f;
	s->sweeps = CAL_SWEEPS;
	bool done = d->execute(d, pull_step, &o);
	s->open = false;
	*slid = o.slid;
	return done;
}

static inline hfi_vec_t mul(hfi_vec_t a, hfi_vec_t b) {
	return (hfi_vec_t){a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x};
}

static inline hfi_vec_t conj_v(hfi_vec_t a) {
	return (hfi_vec_t){a.x, -a.y};
}

// Sweep the q current up and down, with the carrier turning through all
// directions. Each period is counted at the point of the profile nearest
// to its current. A first and a last half wave of half the momentum
// leave the rotor at rest and keep it from drifting in between.
static hfi_drive_t load_step(hfi_fixture_t *d, void *pattern, int k) {
	cal_load_t *o = pattern;
	hfi_sat_t *s = d->state;
	// The steps since the last period belong to the present current.
	float q = (s->axis.x * s->current.y - s->axis.y * s->current.x) / o->step;
	int n = (int)(fabsf(q) + .5f);
	if (n <= HFI_SAT_POINTS) {
		cal_bin_t *b = n ? &o->bin[q < 0.f][n - 1] : &o->idle;
		b->p.x += s->sum[0].x;
		b->p.y += s->sum[0].y;
		b->q.x += s->sum[1].x;
		b->q.y += s->sum[1].y;
		b->r.x += s->sum[2].x;
		b->r.y += s->sum[2].y;
		b->w += s->pole_sq;
		b->at += s->pole_sq * fabsf(q);
	}
	s->sum[0] = s->sum[1] = s->sum[2] = (hfi_vec_t){0};
	s->pole_sq = 0.f;
	if (o->rest) {
		// Let the current fall before the bridge brakes.
		float left = s->current.x * s->current.x + s->current.y * s->current.y;
		if (o->rest > 1) {
			o->rest--;
		} else if (left < .0625f * d->cfg->current * d->cfg->current || k >= 2 * CAL_PERIODS_MAX) {
			return (hfi_drive_t){.mode = HFI_END};
		}
		return (hfi_drive_t){.mode = HFI_OPEN, .volts = o->volts};
	}
	if (o->way * o->ref >= o->top) {
		// A bridge that cannot quite reach the top must not hold the
		// torque until it does. The rotor would run away.
		if (!o->held) {
			o->was = q;
		}
		o->stay += o->way * q > o->top - CAL_NEAR;
		bool still = ++o->held % CAL_STAY == 0;
		if (still) {
			still = o->way * (q - o->was) < CAL_STILL;
			o->was = q;
		}
		if (o->stay >= CAL_STAY || still || o->held >= CAL_HELD) {
			o->way = -o->way;
			o->stay = o->held = 0;
		}
	} else if (fabsf(o->ref - q) < CAL_LAG) {
		float last = o->ref;
		o->ref += o->way * o->slope;
		if (o->way * o->ref > o->top) {
			o->ref = o->way * o->top;
		}
		if (last * o->ref <= 0.f && last != 0.f) {
			// The next half wave begins.
			o->top = HFI_SAT_POINTS;
			bool large = true;
			if (o->last) {
				o->ref = 0.f;
				o->rest = CAL_REST;
			} else if (large && o->way > 0 && k >= CAL_PERIODS && o->bin[0][HFI_SAT_POINTS - 1].w > CAL_MIN_STEPS &&
					o->bin[1][HFI_SAT_POINTS - 1].w > CAL_MIN_STEPS) {
				o->top = .7071f * HFI_SAT_POINTS;
				o->last = true;
			} else {
				o->waves++;
				o->periods = k;
			}
		}
	}
	if (k >= CAL_PERIODS_MAX) {
		o->ref = 0.f;
		o->rest = CAL_REST;
		o->waves = 0;
	}
	// The d current follows the q current that flows, as it does in use.
	float along = fabsf(q) < HFI_SAT_POINTS ? fabsf(q) : HFI_SAT_POINTS;
	float id = o->bias * along * o->step;
	id = max_f(id, o->least);
	return (hfi_drive_t){.mode = HFI_OPEN, .id = id, .iq = o->ref * o->step, .volts = o->volts};
}

// From d = G0 r + G2 conj(r), the two sums are P = G0 R + G2 W and
// Q = G0 W + G2 conj(R). The angle of G2 is twice that of the axis of
// largest response. The axis turns one way for positive q current and as
// far the other way for negative, wherever the pole is.

static bool load_sum(const cal_load_t *o, cal_turn_t *sum, float *weakest, hfi_vec_t from) {
	(void)from;
	*weakest = 1.f;
	for (int k = 0; k < HFI_SAT_POINTS; k++) {
		hfi_vec_t g[2];
		float g0 = 0.f, g2 = 0.f, at = 0.f;
		for (int i = 0; i < 2; i++) {
			const cal_bin_t *b = &o->bin[i][k];
			float det = b->w * b->w - (b->r.x * b->r.x + b->r.y * b->r.y);
			if (!(b->w > CAL_MIN_STEPS && det > .1f * b->w * b->w)) {
				return false;
			}
			hfi_vec_t qr = mul(b->q, b->r), pr = mul(b->p, conj_v(b->r));
			g[i] = (hfi_vec_t){(b->p.x * b->w - qr.x) / det, (b->p.y * b->w - qr.y) / det};
			g0 += (b->q.x * b->w - pr.x) / det;
			g2 += sqrtf(g[i].x * g[i].x + g[i].y * g[i].y);
			at += .5f * b->at / b->w;
		}
		hfi_vec_t both = mul(g[0], conj_v(g[1]));
		sum->turn[k].x += both.x;
		sum->turn[k].y += both.y;
		hfi_vec_t pos = mul(g[0], from), neg = mul(g[1], from);
		sum->direct[k].x += pos.x + neg.x;
		sum->direct[k].y += pos.y - neg.y;
		sum->at[k] += at;
		sum->ratio[k] += g2 / g0;
		float saliency = 2.f * g2 / (g0 + g2);
		if (saliency < *weakest) {
			*weakest = saliency;
		}
	}
	sum->count++;
	return true;
}

// Follow the angle of the axis from point to point, since it can pass a
// quarter turn. With it and the saliency, what a carrier on the pole draws
// across itself. Then take that at each point from the line through the
// nearest two currents that were reached.
static bool load_fit(const cal_turn_t *sum, float *cross, float *weakest, float *slot) {
	*weakest = 1.f;
	(void)slot;
	hfi_vec_t last = {1.f, 0.f};
	float at[HFI_SAT_POINTS + 1] = {0}, found[HFI_SAT_POINTS + 1] = {0}, angle = 0.f;
	for (int k = 0; k < HFI_SAT_POINTS; k++) {
		// A carrier on the pole draws G0 + G2.
		float sn, cs, ratio = sum->ratio[k] / sum->count;
		// The turn has the angle of the axis to a quarter turn. Seen from
		// the pole, the response is along it or across it.
		(void)last;
		(void)angle;
		utils_fast_sincos_call(.5f * utils_fast_atan2_call(sum->turn[k].y, sum->turn[k].x), &sn, &cs);
		if (cs * sum->direct[k].x + sn * sum->direct[k].y < 0.f) {
			sn = -sn;
			cs = -cs;
		}
		// What is left of the saliency for an estimate on the pole.
		float left = 2.f * ratio * cs / (1.f + ratio * cs);
		if (left < *weakest) {
			*weakest = left;
		}
		found[k + 1] = ratio * sn / (1.f + ratio * cs);
		at[k + 1] = sum->at[k] / sum->count;
		last = sum->turn[k];
	}
	for (int k = 1; k <= HFI_SAT_POINTS; k++) {
		int i = k < HFI_SAT_POINTS && at[k] < k ? k + 1 : k;
		if (!(at[i] > at[i - 1] + .25f)) {
			return false;
		}
		cross[k - 1] = found[i - 1] + (found[i] - found[i - 1]) * (k - at[i - 1]) / (at[i] - at[i - 1]);
	}
	return true;
}

// Measure under load with the rotor at the angle that the estimator has,
// and add the result to the sum.
static hfi_cal_result_t load(hfi_fixture_t *d, float bias, float least, cal_turn_t *sum, float *weakest) {
	static cal_load_t o;
	hfi_sat_t *s = d->state;
	o = (cal_load_t){.bias = bias, .way = 1, .slope = CAL_SLOPE, .volts = d->volts,
			.top = .7071f * HFI_SAT_POINTS,
			.step = d->load / (HFI_SAT_POINTS * sqrtf(1.f + bias * bias))};
	o.least = least * d->load;
	o.step = d->load * hfi_sat_span(bias, least) * (1.f / HFI_SAT_POINTS);
	// The carrier is the unit of the measurement. It has to fit beside
	// the voltage that drives the current.
	s->volts = min_f(s->volts, d->carrier);
	turn_carrier(s);
	s->sum[0] = s->sum[1] = s->sum[2] = (hfi_vec_t){0};
	s->pole_sq = 0.f;
	bool done = d->execute(d, load_step, &o);
	s->open = false;
	if (!done) {
		return HFI_CAL_ABORTED;
	}
	hfi_vec_t from = mul(s->axis, s->axis);
	from.y = -from.y;
	bool fit = o.waves > 2 && load_sum(&o, sum, weakest, from);
	if (fit) {
		// What an estimate on the pole has along the profile, and
		// without q current.
		float cross[HFI_SAT_POINTS], left;
		if (load_fit(sum, cross, &left, 0)) {
			*weakest = left;
		}
		const cal_bin_t *b = &o.idle;
		float det = b->w * b->w - (b->r.x * b->r.x + b->r.y * b->r.y);
		if (b->w > .25f * CAL_MIN_STEPS && det > .1f * b->w * b->w) {
			hfi_vec_t qr = mul(b->q, b->r), pr = mul(b->p, conj_v(b->r));
			hfi_vec_t g = mul((hfi_vec_t){(b->p.x * b->w - qr.x) / det, (b->p.y * b->w - qr.y) / det}, from);
			float g0 = (b->q.x * b->w - pr.x) / det;
			left = 2.f * g.x / (g0 + g.x);
			if (left < *weakest) {
				*weakest = left;
			}
		}
	}
	return fit ? HFI_CAL_OK : HFI_CAL_FIT;
}

// How far a line is from an angle, and whether by its other end.
static float fold(float off, bool *flip) {
	utils_norm_angle_rad_call(&off);
	*flip = fabsf(off) > .5f * (float)M_PI;
	if (*flip) {
		off += off > 0.f ? -(float)M_PI : (float)M_PI;
	}
	return off;
}

// How far the scan is from where the rotor should be. The rotor stayed
// where it was pulled to, or it went on as the estimator saw, whichever
// the scan is nearer to. The estimator can see a slide that was none.
static float place(float off, float *slid, bool *flip) {
	bool other;
	float stayed = fold(off, &other), went = fold(off - *slid, flip);
	if (fabsf(stayed) > fabsf(went)) {
		return went;
	}
	*slid = 0.f;
	*flip = other;
	return stayed;
}

// Scan, pull the rotor to a known angle and scan again. The second scan
// has a known pole. It gives the sign of the saturation and the saliency.
// Then measure how load turns the axis of largest response, and whether d
// current keeps more of the saliency.
hfi_cal_result_t hfi_calibrate(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	d->prefer = 0;
	if (!scan(d)) {
		return s->status == HFI_NO_RESPONSE ? HFI_CAL_WEAK : HFI_CAL_ABORTED;
	}
	// A rotor found by its pole vector stays found that way.
	d->prefer = s->polar;
	float angle = s->angle + CAL_TURN, to, off, slid;
	utils_norm_angle_rad_call(&angle);
	to = angle;
	bool flip;
	for (int i = 0;; i++) {
		if (!pull(d, to, &slid)) {
			return HFI_CAL_ABORTED;
		}
		if (!scan(d)) {
			return s->status == HFI_NO_RESPONSE ? HFI_CAL_WEAK : HFI_CAL_ABORTED;
		}
		d->prefer = s->polar ? 1 : -1;
		off = place(s->angle - angle, &slid, &flip);
		if (fabsf(off) < CAL_ALIGNED) {
			break;
		}
		// The pole vector is the rotor, wherever the current left it.
		if (s->polar && fabsf(off) < CAL_BEHIND) {
			break;
		}
		if (i == CAL_TRIES - 1 || fabsf(off) > CAL_BEHIND) {
			return HFI_CAL_MOTION;
		}
		// A rotor at rest away from the current stays as far from it
		// wherever the current goes: friction holds it there, or the
		// reluctance of a rotor with much saliency. Lead the current by
		// as much.
		to -= off;
	}
	float lead = to - angle;
	// Dead time shows as a pole toward the nearest phase. It can outweigh
	// the pole of a rotor that saturates little, but not over the places
	// that the rotor goes to: they are spread over the phases.
	float north = flip ? -s->pole : s->pole, spread = s->pole * s->pole / (s->snr * s->snr + 1e-9f);
	if (!s->polar && s->saliency < CAL_WEAKEST) {
		return HFI_CAL_WEAK;
	}
	if (flip) {
		// Report the pole, not the line.
		s->angle += s->angle > 0.f ? -(float)M_PI : (float)M_PI;
	}
	hfi_cal_t cal = {.invert = (s->pole < 0.f) != flip, .load = d->load};
	// The rotor is where it was pulled to and went on to. The line of
	// largest response can lie some way off the pole, and a current across
	// that line would turn the rotor. Later scans tell how far the rotor
	// moved.
	float pole = angle + slid, first = s->angle - slid, line = s->angle, best = 0.f, weakest;
	bool polar = s->polar;
	if (polar) {
		pole = first = s->angle;
	}
	static const float bias[] = {0.f, .3f, .6f, .6f, .6f, 1.f, 1.f}, least[] = {0.f, 0.f, 0.f, .3f, .6f, .3f, .6f};
	utils_norm_angle_rad_call(&pole);
	cal_turn_t sum = {0};
	for (unsigned i = 0; i < sizeof(bias) / sizeof(bias[0]) && best < CAL_STRONG; i++) {
		if (i > 2 && best >= CAL_ENOUGH) {
			break;
		}
		if (i) {
			if (!scan(d)) {
				return HFI_CAL_ABORTED;
			}
			bool other;
			float turn = fold(s->angle - line, &other);
			pole += turn;
			line += turn;
			utils_norm_angle_rad_call(&pole);
		}
		s->angle = pole;
		cal_turn_t one = {0};
		hfi_cal_result_t code = load(d, bias[i], least[i], &one, &weakest);
		if (code == HFI_CAL_FIT && i > 2) {
			continue;
		}
		if (code) {
			return code;
		}
		// Only a strong motor runs without d current.
		if (i < 2 || weakest > best) {
			best = weakest;
			cal.bias = bias[i];
			cal.floor = least[i];
			sum = one;
		}
	}
	for (int i = 1; i < CAL_PLACES; i++) {
		float next = angle + i * CAL_PLACE;
		utils_norm_angle_rad_call(&next);
		if (!pull(d, next + lead, &slid) || !scan(d)) {
			return HFI_CAL_ABORTED;
		}
		bool other;
		if (fabsf(place(s->angle - first - i * CAL_PLACE, &slid, &other)) > CAL_PLACE_NEAR) {
			break;
		}
		next += slid;
		if (polar) {
			next += fold(s->angle - next, &other);
		}
		north += other ? -s->pole : s->pole;
		spread += s->pole * s->pole / (s->snr * s->snr + 1e-9f);
		float floor = cal.floor;
		pole = s->angle = next;
		cal_turn_t one = {0};
		hfi_cal_result_t code = load(d, cal.bias, floor, &one, &weakest);
		if (code == HFI_CAL_FIT) {
			break;
		}
		if (code) {
			return code;
		}
		for (int k = 0; k < HFI_SAT_POINTS; k++) {
			sum.turn[k].x += one.turn[k].x;
			sum.turn[k].y += one.turn[k].y;
			sum.direct[k].x += one.direct[k].x;
			sum.direct[k].y += one.direct[k].y;
			sum.at[k] += one.at[k];
			sum.ratio[k] += one.ratio[k];
		}
		sum.count++;
	}
	if (!load_fit(&sum, cal.cross, &weakest, 0)) {
		return HFI_CAL_FIT;
	}
	if (north * north < HFI_SAT_POLE_CONFIDENCE * HFI_SAT_POLE_CONFIDENCE * spread) {
		return HFI_CAL_AMBIGUOUS;
	}
	cal.invert = north < 0.f;
	// Report the pole for the caller to compare with the rotor.
	s->angle = pole;
	*result = cal;
	return HFI_CAL_OK;
}
