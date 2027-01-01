#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <mujoco/mujoco.h>
#include <string.h>
#include <time.h>
#include <stdint.h>
#include "robot.h"

// Whole-body tracking for any floating-base humanoid. The robot enters only through the
// MuJoCo model and the description `Robot`, which controller.py derives from that model.
// Compile with -DV=<degrees of freedom> -DU=<driven joints>. Storage and prediction use
// MuJoCo joint order; the optimizer orders its controls legs, waist, arms.
// Gains for ordinary and fast locomotion, fitted in simulation on the X2.
// 0..7 pose and rate, 8..10 foot, 11..18 balance and drift, 19..25 input, 26..30 contact,
// 31..36 running, 37..40 shear, friction, slew and saturation.
static const double fast_gain[] = {47.836, 2391.5, 172.6,   20.361,    146.04, 45.33,  .0085857, .010517, 340.52,
                                   525.99, 2.6574, 7409.5,  420.71,    .97247, 1.2838, .31197,   15.0,    0.1214,
                                   .1045,  9.8865, .079056, 1.4786,    .1799,  .15183, .33399,   1.38,    513.28,
                                   .44948, 300.0,  35.805,  .00039096, .58357, .72696, .087516,  .77928,  1.0036,
                                   .95996, .5491,  .49042,  .10529,    .12595};
static const double reference_gain[] = {
    73.81,   2287.9, 141.46, 18.993, 198.63, 57.198, .004781, .0051869, 551.16,  331.03, 2.9234,
    11993.0, 848.75, 1.1,    1.0883, .31342, 15.501, .078407, .09411,   5.2144,  .1078,  1.4069,
    .17516,  .14583, .47069, 1.38,   830.79, .58339, 364.14,  35.712,   .001268, .8,     .55,
    .05,     .75,    1.2,    .85,    .46,    .28,    .045,    .2};
// Multipliers and shifts of the gains, for experiments: -DGM="K[17]*=2;"
#ifndef GM
#define GM
#endif
#ifndef K_REACH
#define K_REACH 1.
#endif
#ifndef K_KICK
#define K_KICK 1.
#endif
#ifndef MODE_MAX
#define MODE_MAX 1.
#endif
#ifndef RUN_MAX
#define RUN_MAX 1.
#endif
#ifndef SLIP_MAX
#define SLIP_MAX 1.
#endif
#ifndef BRAKE_MAX
#define BRAKE_MAX 1.
#endif
#ifndef LEAP_ON
#define LEAP_ON 1
#endif
static double cpu(void) {
	struct timespec t;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

#define RANGE(i, start, stop) for (int i = (start); i < (stop); i++)
#define FOR(i, n) RANGE (i, 0, n)
// Row layout: q and v tangent errors, constant B, actions starting at X.
#define Q (V + 1)
#define X (2 * V + 1)
#define B (X - 1)
// Lanes of 16 floats where the processor has them, else of 8.
#ifndef LANE
#ifdef __AVX512F__
#define LANE 16
#else
#define LANE 8
#endif
#endif
#define N ((X + U + LANE - 1) / LANE * LANE)
// Vector widths in lanes: V + 1, X and N columns.
#define WV ((V + LANE) / LANE)
#define WX ((X + LANE - 1) / LANE)
#define WN (N / LANE)
#define H 30
#ifndef HORIZON
#define HORIZON 23
#endif
#ifndef RESWEEP
#define RESWEEP .05
#endif
#ifndef RELAX
#define RELAX .57
#endif
#ifndef G_PREV
#define G_PREV 1.185
#endif
#ifndef G_FIRST
#define G_FIRST 1.75
#endif
#ifndef DRAG_FROM
#define DRAG_FROM .3
#endif
#ifndef DRAG_SPAN
#define DRAG_SPAN .3
#endif
#ifndef DRAG_PLAN
#define DRAG_PLAN 1.
#endif
#ifndef DRAG_FEED
#define DRAG_FEED 0.
#endif
#ifndef DRAG_SOFT
#define DRAG_SOFT .5
#endif
#ifndef SWEEPS
#define SWEEPS 2
#endif
#ifndef GRIP
#define GRIP .8 // the circle of the plan is wider than MuJoCo's pyramid, the estimate 10 % high on slippery floors
#endif
#define DT .02
_Static_assert(U >= 8 && U <= NJ && V >= 18, "layout");
// Nominal drive parameters. The velocity coefficient has its actuator sign.
#define KP(j) m->actuator_gainprm[10 * (j)]
#define VBIAS(j) m->actuator_biasprm[10 * (j) + 2]
#define CAP(j) m->actuator_forcerange[2 * (j) + 1]
typedef float row[N];
typedef const double *Input;
typedef double Positions[14][3], Rotations[14][4], Rates[V], Padded[(V + 3) / 4 * 4];
typedef const mjModel *Plant;


typedef struct {
	double q[Q], v[V], u[NJ], desired[U];
	// Once the dynamics are projected, reuse their rows for feedback gains.
	_Alignas(32) row F[V];
	row feet[2][6];
	float marker[10][3][B + 1];
	double J[3][V], L[3][V];
	float palm[2][6][B + 1]; // palm points against the reference's, in the world
} Node;
// Centre of mass of the reference and its velocity with the share of the angular momentum, per visible frame.
typedef struct { double key[3], c[3], v[3]; } Mass;
typedef struct {
	Node node[H + 2];
	double mem[32];
	Mass mass[51];
} Work;
size_t work_size(void) { return sizeof(Work); }
size_t robot_size(void) { return sizeof(Robot); }
typedef struct {
	Input q, v, prev;
	const double (*p)[3], (*r)[4];
	double wheel, guard, low, icp[2], locked[2], drift[2], gamma, gain, home[2], calm;
	float (*tilt)[B+1];
} Ref;
typedef struct {
	double weight[2], point[2], locked[2], gamma;
} Support;

static inline double blend(double a, double b, double weight) {
	return a + weight * (b - a);
}
static double unit(double x) {
	return fmin(1, fmax(0, x));
}

static void geometry(Plant m, mjData *d) {
	mj_kinematics(m, d);
	mj_comPos(m, d);
}
static void momentum(Plant m, mjData *d) {
	geometry(m, d);
	mj_comVel(m, d);
	mj_subtreeVel(m, d);
}

// The palm points in the wrist frame, and the weight that holds them at their place in the world.
static const double PALM[2][3] = {{.0415, .003, 0}, {.0415, -.003, 0}};
#ifndef HOME_REACH
#define HOME_REACH .15
#endif
#ifndef BASE_POS
#define BASE_POS 80.
#endif
#ifndef SHAKE_AT
#define SHAKE_AT .045
#endif
#ifndef SHAKE_SPAN
#define SHAKE_SPAN .04
#endif
#ifndef SHAKE_FADE
#define SHAKE_FADE .02
#endif
#ifndef BASE_SHAKEN
#define BASE_SHAKEN 1.
#endif
#ifndef PALM_SHAKEN
#define PALM_SHAKEN .35
#endif
#ifndef TRIM_RATE
#define TRIM_RATE 0
#endif
#ifndef TRIM_KEEP
#define TRIM_KEEP .995
#endif
#ifndef TRIM_MAX
#define TRIM_MAX .06
#endif
#ifndef PALM_ARMS
#define PALM_ARMS 0.
#endif
#ifndef TURN_ARMS
#define TURN_ARMS 0.
#endif
#ifndef PALM_TURN
#define PALM_TURN 120.
#endif
#ifndef ARM_POS
#define ARM_POS 1.
#endif
#ifndef WAIST_POS
#define WAIST_POS 1.
#endif
#ifndef PALM_GAIN
#define PALM_GAIN 2000.
#endif
#ifndef PALM_REACH
#define PALM_REACH .30
#endif

// Vertical component of a body's up vector.
static double up(Input q) {
	return 1 - 2 * (q[1] * q[1] + q[2] * q[2]);
}

// The rules below were written in the X2's own heights: its hips stand at 0.6403 m, its
// ankles 0.073 m above the sole and its torso body at 0.7954 m. These maps express another
// robot's heights and lengths in those terms, and back.
static inline double hx(Body R, double z) { return .6403 + (z - R->hip_z) / R->len; }
static inline double fx(Body R, double z) { return .073 + (z - R->depth) / R->len; }
static inline double cx(Body R, double z) { return .7954 + (z - R->chest_z) / R->len; }
static inline double hip_height(Body R, double x) { return R->hip_z + (x - .6403) * R->len; }
// Mean height of the two hip bodies, slots 1 and 4. It does not depend on where the floating base is.
static inline double hips(const double (*p)[3]) { return .5 * (p[1][2] + p[4][2]); }

static void support(Body R, const Positions *p, const Rotations *r, const Rates *vel, double air, Support *s, int len) {
	// Back up support through flight. A foot keeps its share until it moves.
	double tau = R->tau, grounded = 1 / (1 + DT * R->tau * R->w2) - .00325;
	s += len - 1;
	mju_addScl(s->point, p[len - 1][0], vel[len - 1], tau, 2);
	mju_zero(s->locked, 2);
	for (int i = len - 2; i >= 0; i--) {
		s--;
		double point[3] = {0}, step[2], sum = 0;
		FOR (k, 2) {
			int id = 3 + 3 * k;
			Input f = p[i][id], q = r[i][id];
			step[k] = mju_dist3(f, p[i + 1][id]) / R->len;
			double w = exp(-fmax(fx(R, f[2]) - .09, 0) / .035 - step[k] / .0086);
			sum += s->weight[k] = w;
			double center[3];
			mju_rotVecQuat(center, (double[]){R->cx, 0, 0}, q);
			mju_addTo3(center, f);
			mju_addToScl3(point, center, w);
		}
		double alpha = .074;
		if (air) {
			// Approximate vertical support by ground proximity.
			double g = unit((.22 - fx(R, fmin(p[i][3][2], p[i][6][2]))) / .08);
			double b = 1 / (1 + DT * tau * R->w2 * g);
			tau = (tau + DT) * b;
			alpha += air * (grounded - b);
		}
		s->gamma = blend(R->tau, tau, air);
		FOR (k, 2) {
			double x = sum > .08 ? point[k] / sum : p[i][0][k];
			s->weight[k] /= fmax(.08, sum);
			s->point[k] = blend(s[1].point[k], x, alpha);
			s->locked[k] = blend(s[1].locked[k] * exp(-step[k] / .09), s->weight[k], alpha);
		}
	}
}

static double low_support(Body R, const Positions p, const Rotations r) {
	// Reduce upright balance feedback at knee and hand support.
	double z = hx(R, hips(p)), height = z;
	FOR (b, 2) {
		int a = 10 + 3 * b;
		height = fmin(height, p[a][2] / R->len + .165 - .145 * fmax(0., up(r[a])));
	}
	double hands = fmin((.38 - height) / .12, (.56 - z) / .12);
	double knees = fmin(.82, (.19 - fmin(p[2][2], p[5][2]) / R->len) / .11);
	return unit(fmax(fmin(hands, 1.44 - z * 1.65), knees));
}

static double clip(double x, double a) {
	return fmax(-a, fmin(x, a));
}
static void add(float *restrict a, float k, const float *restrict b) {
	FOR (i, N)
		a[i] += k * b[i];
}
static void cost(row *P, const float *j, float w, int width) {
	FOR (i, width)
		if (j[i]) {
			float z = w * j[i];
			FOR (k, width)
				P[i][k] += z * j[k];
			P[i][B] += z * j[B];
		}
}
static void error(Plant m, float *x, Input q, Input v, Input q1, Input v1) {
	double t[V];
	mj_differentiatePos(m, t, 1, q, q1);
	FOR (i, V)
		x[i] = t[i], x[V + i] = v1[i] - v[i];
}

typedef float lanes __attribute__((vector_size(4 * LANE), aligned(1), may_alias));
// Tree elimination reads only lower triangles, so row updates can round up to four
// doubles. The rows are padded for it: without padding, column V would be the next row. The final solve also propagates derivatives.
#define ANCESTOR(j, i) for (int j = m->dof_parentid[i]; j >= 0; j = m->dof_parentid[j])
static inline void solve(Plant m, Padded D[V], double *restrict rhs, double *restrict x, row *F) {
	for (int i = V; i--;) {
		D[i][i] = 1 / fmax(1e-10, D[i][i]);
		x[i] = rhs[i] * D[i][i];
		// Every branch of a floating-base robot descends from the six base axes.
#define ELIMINATE(j) do { \
			double a = D[i][j] * D[i][i]; \
			FOR (k, (j | 3) + 1) D[j][k] -= a * D[i][k]; \
			rhs[j] -= a * rhs[i]; \
			if (F) add(F[j], -a, F[i]); \
		} while(0)
		for (int j = m->dof_parentid[i]; j >= 6; j = m->dof_parentid[j]) ELIMINATE(j);
#pragma GCC unroll 6
		for (int j = 6; j--;) if (j < i) ELIMINATE(j);
#undef ELIMINATE
		if (F) FOR (k, N) F[i][k] *= (float)D[i][i];
	}
	FOR (i, V) {
		lanes z[WN];
		if (F) memcpy(z, F[i], sizeof z);
		ANCESTOR (j, i) {
			double a = D[i][j] * D[i][i];
			x[i] -= a * x[j];
			if (F)
				FOR (k, WN) z[k] -= (float)a * ((lanes *)F[j])[k];
		}
		if (F) memcpy(F[i], z, sizeof z);
	}
}

// Residual outside the requested fraction of the joint's travel.
static inline double stop(Plant m, int j, double x, double scale, double pad) {
	Input a = m->jnt_range + 2 * (j + 1);
	double margin = (.5 - scale) * (a[1] - a[0]) + pad;
	return x - fmax(a[0] + margin, fmin(x, a[1] - margin));
}
static inline double excess(Body R, double v, int j, double fraction) {
	return v - clip(v, fraction * R->speed[j]);
}
// Share of the torque limit that the motor's curve leaves at joint speed v. `drive` is the
// sign of the torque: without a braking limit only the accelerating torque tapers.
static inline double curve(Body R, int j, double v, double drive) {
	if (!R->brake_limited && drive * v <= 0) return 1;
	return unit(R->taper[j] * (1 - fabs(v) / R->speed[j]));
}

void linearize(mjModel *m, mjData *d, Body R, double *a, double *b) {
	double *f = m->actuator_forcerange, full[2 * NJ];
	mju_copy(full, f, 2 * NJ);
	FOR (i, NJ) {
		double v = d->qvel[6 + i];
		f[2 * i] *= curve(R, i, v, -1);
		f[2 * i + 1] *= curve(R, i, v, 1);
	}
	if (a) mjd_transitionFD(m, d, 1e-6, 0, a, b, NULL, NULL);
	mj_step(m, d);
	mju_copy(f, full, 2 * NJ);
}
static int tick(mjModel *m, mjData *d, Body R) {
	// Resolve small bearing drag as a bounded applied effort. Leave
	// the support and stop constraints in the full contact solve.
	if (m->opt.disableflags & mjDSBL_FRICTIONLOSS) FOR (j, NJ) {
		int i = j + 6;
		double v = d->qvel[i], bearing = m->dof_frictionloss[i];
		d->qfrc_applied[i] = -(bearing) * v / sqrt(v*v + .25);
	}
	linearize(m, d, R, NULL, NULL);
	FOR (i, mjNWARNING)
		if (d->warning[i].number) return 0;
	return 1;
}

// Test IEEE binary32 even with finite-math optimizations.
static uint32_t bits(float f) {
	uint32_t value;
	memcpy(&value, &f, sizeof value);
	return value;
}
// Last degree of freedom that moves a body: its own joint's, or its parent's if it is welded on.
static int last_dof(Plant m, int id) {
	while (id > 1 && !m->body_dofnum[id]) id = m->body_parentid[id];
	return m->body_dofadr[id] + m->body_dofnum[id] - 1;
}
// Exact derivatives of the contact lever arms under the soles, and of the momentum (0 or 1).
#ifndef LEVERS
#define LEVERS 1
#endif
#ifndef FLOW
#define FLOW 1
#endif
// Velocity of a sole's corner at fixed rates, differentiated by pose. The base spins about body axes, a hinge turns
// only what hangs on it. The leg's joints are the consecutive degrees of freedom start .. end.
static void sole_rate(double y[3][V], const double (*j)[V], Input vel, Input x, Input axes, int start, int end) {
	double spin[3] = {0}, tail[3];
	FOR (k, 3) tail[k] = vel[k] - x[k];
	RANGE (a, 3, end + 1) {
		if (a >= 6 && a < start) continue;
		if (a == start) FOR (k, 3) RANGE (b, 3, 6) tail[k] -= j[k][b] * x[b];
		Input e = axes + 6 * a;
		FOR (k, 3) {
			int p = (k + 1) % 3, q = (k + 2) % 3;
			y[k][a] = e[p] * tail[q] - e[q] * tail[p];
			if (a >= 6) y[k][a] += spin[p] * j[q][a] - spin[q] * j[p][a];
		}
		FOR (k, 3) {
			spin[k] += e[k] * x[a];
			if (a >= 6) tail[k] -= j[k][a] * x[a];
		}
	}
}
// Change of the linear momentum's map with the pose, for the rates before (v) and after (x) the step.
static __attribute__((noinline)) void flow(const int *parent, Input axes, double M[V][V], Input v, Input x, row F[V]) {
	double w[V][3][2] = {0}, t[V][3][2] = {0}, u[V][2];
	for (int i = V; i-- > 3;) {
		u[i][0] = v[i] - x[i], u[i][1] = x[i];
		FOR (k, 3) FOR (c, 2) {
			t[i][k][c] += M[k][i] * u[i][c];
			t[i < 6 ? i - 1 : parent[i]][k][c] += t[i][k][c];
		}
	}
	row r[3] = {0};
	float h[3][V] = {0};
	RANGE (i, 3, V) {
		double (*b)[2] = w[i < 6 ? i - 1 : parent[i]], (*s)[2] = t[i < 6 ? 3 : i];
		Input a = axes + 6 * i;
		FOR (k, 3) {
			int p = (k + 1) % 3, q = (k + 2) % 3;
			double y[2];
			FOR (c, 2) {
				w[i][k][c] = b[k][c] + a[k] * u[i][c];
				y[c] = a[p] * s[q][c] - a[q] * s[p][c];
				if (i >= 6) y[c] += b[p][c] * M[q][i] - b[q][c] * M[p][i];
			}
			r[k][i] = y[0];
			double g = 2 * y[1];
			if (i < 6) RANGE (j, 3, 6)
				g += x[j] * (axes[6*j+p] * M[q][i] - axes[6*j+q] * M[p][i] - a[p] * M[q][j] + a[q] * M[p][j]);
			h[k][i] = -DT * g;
		}
	}
	FOR (k, 3) {
		row z;
		memcpy(z, r[k], sizeof z);
		FOR (j, V) add(z, h[k][j], F[j]);
		memcpy(r[k], z, sizeof z);
	}
	float scale = .5 / M[0][0];
	FOR (i, V) {
		float a = scale * F[i][V], b = scale * F[i][V+1], c = scale * F[i][V+2];
		FOR (j, N) F[i][j] += a * r[0][j] + b * r[1][j] + c * r[2][j];
	}
}
static int advance(mjModel *m, mjData *d, Body R, Node *n, Input K, int exact, int wheel, double mu, int sample) {
	row *F = n->F;
	memset(F, 0, sizeof(n->F));
	if (exact) {
		// Implicitfast leaves the start-of-step geometry, inertia and bias
		// available until the next step. Reuse them for costs and derivatives.
		mju_copy(d->ctrl, n->u, NJ);
		mju_zero(d->qacc_warmstart, V);
		if (!tick(m, d, R)) return 0;
	} else {
		geometry(m, d);
		mj_comVel(m, d);
		mj_makeM(m, d);
		mj_rne(m, d, 0, d->qfrc_bias);
	}
	double M[V][V], drive[V], x[V];
	Padded D[V];
	mj_fullM(m, d, *M);
	// Every 100 ms, rotate and shift the base momentum rows to the COM.
	if (sample) {
		double arm[3];
		mju_sub3(arm, d->xpos + 3, d->subtree_com + 3);
		mju_scl(*n->J, *M, 1 / m->body_subtreemass[1], 2 * V);
		mju_mulMatMat(*n->L, d->xmat + 9, M[3], 2, 3, V);
		FOR (k, 2)
			FOR (i, V)
				n->L[1 - k][i] += (1 - 2 * k) * (arm[2] * M[k][i] - arm[k] * M[2][i]);
	}
	mju_copy(x, n->v, V);
	mju_mulMatVec(drive, *M, x, V, V);
	// A joint at its stop gains inertia. The X2's values, scaled as m l^2.
	double hard = R->mass * R->len * R->len;
	FOR (i, V) {
		FOR (j, V)
			F[i][V + j] = M[i][j];
		drive[i] -= DT * d->qfrc_bias[i];
		if (i < 6) continue;
		double gap = stop(m, i - 6, n->q[i + 1] + DT * .6 * n->v[i], .5, 0);
		if (gap) {
			double k = (R->kind[i - 6] == LEG ? 1.2 : .5) * hard;
			M[i][i] += k;
			drive[i] += k * (.6 * n->v[i] - gap / DT);
			F[i][i] -= k / DT;
		}
	}
	// The first two groups sample the soles. Remaining groups sample limb capsules.
	double J[64][3][V], point[64][3], force[V][2] = {0}, shear[V][3] = {0};
	int ids[64], count = 0, nfoot = 0;
	double crouch = hx(R, .5 * (d->xpos[3 * R->track[1] + 2] + d->xpos[3 * R->track[4] + 2]));
	int end = crouch < .61 || wheel ? m->ngeom : 1;
	for (int g = -1; g < end && count <= 62; g++) {
		int foot = g < 1, id = foot ? R->foot[g + 1] : m->geom_bodyid[g];
		if (!foot && (id == R->foot[0] || id == R->foot[1] || !m->geom_contype[g])) continue;
		Input p = foot ? d->xpos + 3 * id : d->geom_xpos + 3 * g;
		Input rot = foot ? d->xmat + 9 * id : d->geom_xmat + 9 * g;
		double h = foot ? 0 : m->geom_type[g] == mjGEOM_CAPSULE ? m->geom_size[3 * g + 1] : 0;
		FOR (c, foot ? 4 : h ? 2 : 1) {
			double *pt = point[count];
			if (foot) {
				mju_mulMatVec3(pt, rot, (double[3]){c % 2 ? R->x1 : R->x0, c < 2 ? R->hw : -R->hw, -R->depth});
				mju_addTo3(pt, p);
			} else {
				FOR (k, 3)
					pt[k] = p[k] + (c ? h : -h) * rot[3 * k + 2];
				pt[2] -= m->geom_size[3 * g];
			}
			if (pt[2] > (foot ? .1 : .045) * R->len) continue;
			mj_jac(m, d, *J[count], NULL, pt, id);
			ids[count++] = id;
			nfoot += foot;
		}
	}
	double f[V], damp[V], cap[V], drag[V];
	RANGE (i, 6, V) {
		int j = i - 6;
		double kp = DT * KP(j), kd = -DT * VBIAS(j), v = n->v[i];
		drag[i] = .35 * kd + .004 * kp;
		damp[i] = .65 * kd + .004 * kp;
		M[i][i] += DRAG_PLAN * DT * m->dof_frictionloss[i] / sqrt(v * v + DRAG_SOFT * DRAG_SOFT);
		f[i] = kp * (n->u[j] - n->q[i + 1]) - drag[i] * v;
		cap[i] = DT * CAP(j) * curve(R, j, v, f[i]);
	}
	FOR (iter, 4) {
		int last = iter == 3;
		double rhs[V];
		mju_copy(rhs, drive, V);
		// The implicit contact step uses the final velocity to move the
		// joints. Refresh the moving inertia forces for that velocity.
		if (last && !exact) {
			double predicted[V];
			mju_copy(d->qvel, x, V);
			mj_comVel(m, d);
			mj_rne(m, d, 0, predicted);
			FOR (i, V) rhs[i] += 1.0 * DT * (d->qfrc_bias[i] - predicted[i]);
		}
		FOR (i, V) mju_copy(D[i], M[i], V), mju_zero(D[i] + V, sizeof(*D) / sizeof(double) - V);
		RANGE (i, 6, V) {
			double ratio = fmin(1., cap[i] / (fabs(f[i] - damp[i] * x[i]) + 1e-6));
			D[i][i] += ratio * damp[i];
			rhs[i] += ratio * f[i];
			if (last) {
				double gain = ratio * blend(1, ratio, K[40]), spring = gain * (DT * KP(i - 6));
				F[i][V + i] -= gain * drag[i];
				F[i][i] -= spring;
				if (R->column[i - 6] >= 0) F[i][X + R->column[i - 6]] = spring;
			}
		}
		// Stack all active contact rows for one matrix-vector product.
		double speeds[64][3];
		mju_mulMatVec(*speeds, **J, x, 3 * count, V);
		FOR (c, count) {
			double *vel = speeds[c], (*j)[V] = J[c];
			int id = ids[c], foot = c < nfoot;
			double cs = foot ? K[28] : fmin(1350. * R->mass, 220. / m->body_invweight0[2 * id]);
			double rate = foot ? K[29] : 26;
			// Smoothed unilateral normal force and slip-dependent friction.
			double y = vel[2] + rate * point[c][2];
			double e = sqrt(y * y + K[30]);
			double normal = cs * (e - y);
			if (!last && normal < .5 * R->mass) continue;
			double k = normal / e;
			double t = fmin(K[26], (foot ? mu : .74) * normal / sqrt(.0001 + vel[0] * vel[0] + vel[1] * vel[1]));
			double slip = t < K[26] && normal > R->mass ? K[37] / e : 0;
			int tip = last_dof(m, id), corner = LEVERS && last && foot;
			double yq[3][V];
			if (corner) {
				memset(yq, 0, sizeof yq);
				sole_rate(yq, j, vel, x, d->cdof, tip + 1 - R->legs / 2, tip);
			}
			for (int i = tip; i >= 0; i = m->dof_parentid[i]) {
				double a = DT * t * j[0][i], h = DT * t * j[1][i], z = DT * k * j[2][i];
				rhs[i] += DT * j[2][i] * (normal + k * vel[2]);
				FOR (l, i + 1)
					D[i][l] += a * j[0][l] + h * j[1][l] + z * j[2][l];
				if (last) {
					FOR (l, 2)
						force[i][l] += DT * normal * j[l][i];
					if (corner) {
						// The tangential force turns with the lever that carries it.
						shear[i][0] += DT * t * j[2][i] * vel[1];
						shear[i][1] -= DT * t * j[2][i] * vel[0];
						shear[i][2] += DT * t * (j[1][i] * vel[0] - j[0][i] * vel[1]);
					}
					z -= slip * (a * vel[0] + h * vel[1]);
					FOR (l, V)
						F[i][l] -= rate * z * j[2][l];
					if (corner) FOR (l, V)
						F[i][l] -= z * yq[2][l] + a * yq[0][l] + h * yq[1][l];
				}
			}
		}
		if (last) {
			// Combine vertical contact and gravity loads before taking their joint derivatives.
			RANGE (b, 3, V) {
				// The translational mass rows already contain the mass-weighted COM Jacobian.
				FOR (l, 2)
					force[b][l] -= 9.81 * DT * M[l][b];
				for (int a = b; a >= 3; a = m->dof_parentid[a]) {
					double k = d->cdof[6 * a] * force[b][1] - d->cdof[6 * a + 1] * force[b][0] + mju_dot3(d->cdof + 6 * a, shear[b]);
					F[a][b] += k;
					if (a != b) F[b][a] += k;
				}
			}
		}
		solve(m, D, rhs, x, last ? F : NULL);
	}
	if (FLOW) flow(m->dof_parentid, d->cdof, M, n->v, x, F);
	if (!exact) {
		// Diverging coarse forecasts end the horizon at the last valid state.
		if (bits(mju_dot(x, x, V)) > bits(4096.f)) return 0;
		mju_copy(d->qvel, x, V);
		mj_integratePos(m, d->qpos, x, DT);
	}
	return 1;
}
// Accumulate a row of N, X or V + 1 floats, retaining fixed-width
// partial sums in registers. The coefficient expression uses j as its row index.
#define ACCUMULATE(z, source, length, coeff, width) \
	FOR (j, length) FOR (lane, width) \
		(z)[lane] += (coeff) * ((lanes *)(source)[j])[lane]
#define PROJECT(dst, source, coeff, width, seed) do { \
	lanes z[width] = {0}; \
	((float *)z)[V] = seed; \
	ACCUMULATE(z, source, V, coeff, width); \
	memcpy(dst, z, sizeof z); \
} while(0)
// For a body-frame error, the next angle perturbation is A dq + dt J dv'.
// A is the inverse incremental rotation and J the right Jacobian. The usual
// pullback below already adds dt dv', so first apply [A, dt (J - A)].
static void transport(const Node *n, row *P) {
	double angle[3], a[9], j[9];
	mju_subQuat(angle, n[1].q + 3, n->q + 3);
	mjd_quatIntegrate(angle, 1, a, j, NULL);
	float R[9], D[9];
	FOR (k, 9) {
		R[k] = a[k];
		D[k] = DT * (j[k] - a[k]);
	}
	// Right multiply the Hessian, then left multiply it and the gradient.
	FOR (i, B) {
		float *p = P[i] + 3, x = p[0], y = p[1], z = p[2];
		FOR (k, 3) {
			p[k] = R[k]*x + R[k+3]*y + R[k+6]*z;
			p[V+k] += D[k]*x + D[k+3]*y + D[k+6]*z;
		}
	}
	FOR (i, X) {
		float x = P[3][i], y = P[4][i], z = P[5][i];
		FOR (k, 3) {
			P[3+k][i] = R[k]*x + R[k+3]*y + R[k+6]*z;
			P[V+3+k][i] += D[k]*x + D[k+3]*y + D[k+6]*z;
		}
	}
}

// One Riccati stage. P holds the value Hessian and gradient.
// Work in float for the dense updates and double for the simulated trajectory.
static int backward(Plant m, Body R, Node *n, const Node *map, Ref ref, row *P, int last, int stage, Input K) {
	int first = !stage;
	row *F = n->F;
	double low = ref.low, area = 1 / (R->len * R->len);
	int adjacent = first && ref.guard && low < .15;
	if (last) memset(F[U], 0, sizeof(row));
	_Alignas(64) row G[V];

	if (!last) {
		// Alternate late upright stages hold the warm arm and waist targets.
		int drives = ref.guard && !low && stage > 6 && (stage & 1) ? R->legs : U;
		// Retain arm commands on alternate distant stages of a cartwheel.
		if (ref.wheel && stage > 8 && (stage & 1)) drives = R->legs;

		transport(n, P);
		// Share one product for the position block and its transpose.
		FOR (i, V) {
			float *v = P[i+V];
			add(v, .02f, P[i]);
			FOR (j, V) v[j+V] += .02f * v[j];
			PROJECT(G[i], F, v[j+V], WN, 0);
			FOR (j, V) {
				G[i][j] += v[j];
				v[j] = .5f*(G[i][j] + v[j]);
			}
			G[i][B] = v[V] = v[B];
		}
		if (!first) {
			FOR (i, V) PROJECT(P[i]+V, P+V, F[j][i], WV, P[i][B]);
			FOR (i, V) FOR (j, V) P[i][j] += P[i][j+V] + P[j][i+V];
		}
		FOR (i, drives) {
			int k = i + X, a = R->motor[i];
			PROJECT(P[k], G, F[j][k], WN, 0);
			FOR (j, V) P[j][k] = P[k][j];
			// Penalize distance from a damping-compensated command in motor
			// effort units. Additional diagonal curvature damps the update.
			float w = fminf(2.65, KP(a) / CAP(a)), *u = P[k];
			if (ref.prev) {
				double beta = G_PREV * (first ? G_FIRST : 1.) * blend(low, 1, K[39]) * (22 * w * w + 1.8);
				u[k] += beta;
				double center = adjacent && R->kind[a] != ARM ? 1 / (.68 + .18 * low) : 1.;
				u[B] += beta * (n->u[a] - ref.prev[a]) * center;
				if (stage == 1) F[U][i] = beta;
			}
			double next = adjacent ? n[1].F[U][i] : 0;
			if (next > 0) {
				u[k] += next;
				u[B] += next * (n->u[a] - n[1].u[a] - n[1].F[i][B]);
			}
			double penalty = (K[19] * w * w + K[20]) * (1 + 1.2 * low);
			u[k] += K[21] * penalty;
			u[B] += penalty * (n->u[a] - n->desired[i]);
		}
		// Pivot the control block, then substitute its feedback into the value.
		for (int k = X + drives - 1; k >= X; k--) {
			if (bits(P[k][k]) - 0x00800000u >= 0x7f000000u) return 0;
			float inv = -1 / P[k][k];
			FOR (i, N)
				P[k][i] *= inv;
			RANGE (i, X, k)
				add(P[i], P[i][k], P[k]);
		}
		// Eliminate controls in the velocity image.
		// Keep the gain in the pivot row until all uses of the transition.
		FOR (i, drives + !first * V) {
			float *a = i < drives ? P[X+i] : G[i-drives];
			lanes z[WX];
			memcpy(z, a, sizeof z);
			ACCUMULATE(z, P+X, i < drives ? i : drives, a[X+j], WX);
			memcpy(a, z, sizeof z);
			if (i < drives) {
				int invalid = 0;
				FOR (j, X) invalid |= (bits(a[j]) << 1) >= 0xff000000u;
				if (invalid) return 0;
			}
		}

		if (!first) {
			// Only the position square and its gradient need a separate substitution.
			FOR (i, V) {
				lanes z[WV];
				memcpy(z, P[i], sizeof z);
				FOR (j, drives) {
					FOR (k, WV) z[k] += P[i][X+j] * ((lanes *)P[X+j])[k];
					P[i][B] += P[i][X+j] * P[X+j][B];
				}
				memcpy(P[i], z, sizeof z);
			}
			FOR (i, V) {
				PROJECT(P[i+V], G, F[j][V+i], WX, 0);
				FOR (j, V) P[j][V+i] = P[V+i][j];
			}
		}
		// Feedback replaces the expired dynamics for the next warm start.
		memcpy(F, P+X, drives * sizeof(row));
		memset(F+drives, 0, (U-drives) * sizeof(row));
	} else
		memset(P, 0, B * sizeof(row));
	if (first) return 1;
	row x = {0};
	error(m, x, ref.q, ref.v, n->q, n->v);
	FOR (k, 2)
		x[k] -= ref.drift[k] - ref.home[k];
	// Position and velocity share the same six groups: base x and y, z, rotation, legs, waist, arms.
	const double scale[] = {ref.guard ? 20 : 9, 0, 4, 1.8, 1.5, 3};
	FOR (i, B) {
		int j = i % V, kind = j < 6 ? 0 : R->kind[j - 6];
		int g = j < 6 ? (j >= 2) + (j >= 3) : kind == LEG ? 3 : kind == ARM || kind == PASSIVE ? 5 : 4;
		float w = K[g] * (1 + scale[g] * low);
		if (i < 2) w *= blend(BASE_SHAKEN, BASE_POS, ref.calm);
		if (i >= V) w *= K[6 + (j >= 6)];
		else if (g >= 4) w *= g == 5 ? ARM_POS : WAIST_POS;
		P[i][i] += w;
		P[i][B] += x[i] * w;
	}
	if (low)
		FOR (b, 10)
			FOR (k, 3)
				cost(P, n->marker[b][k], low * (ref.guard ? 545 : 300) * area, V);
	if (ref.tilt)
		FOR (k, 3) cost(P, ref.tilt[k], low * 185, V);
	// Penalize predicted joint travel before it reaches the mechanical stop.
	FOR (a, U) {
		int j = R->motor[a], i = j + 6;
		// Keep the planned speed below the drive's taper.
		double v = n->v[i], dv = excess(R, v, j, .875);
		if (dv) {
			P[V + i][V + i] += 1;
			P[V + i][B] += dv;
		}
		double lead = .024 * (1 - low);
		double gap = stop(m, j, n->q[i + 1] + lead * v, .48 - .044 * low, 0);
		if (gap) {
			row r = {0};
			r[i] = 1;
			r[i + V] = lead;
			r[B] = gap;
			cost(P, r, 1400 - 1220 * low, B);
		}
	}
	FOR (b, 2)
		FOR (k, 6)
			cost(P, n->feet[b][k], k >= 3 ? K[10] : K[k == 2 ? 8 : 9] * (1 - .62 * low), V);
	FOR (b, 2) FOR (k, 6) cost(P, n->palm[b][k], (k < 3 ? PALM_GAIN * blend(PALM_SHAKEN, 1, ref.calm) * area : PALM_TURN) * (last ? 2 : 1), V);
	// The arms alone do more: this part does not pull at the base, whose balance is not theirs to spend.
	if (PALM_ARMS || TURN_ARMS) FOR (b, 2) FOR (k, 6) {
		row own = {0};
		FOR (a, NJ) if (R->kind[a] == ARM) own[6 + a] = n->palm[b][k][6 + a];
		own[B] = n->palm[b][k][B];
		cost(P, own, (k < 3 ? PALM_ARMS * blend(PALM_SHAKEN, 1, ref.calm) * area : TURN_ARMS) * (last ? 2 : 1), V);
	}
	// Project the two foot errors onto the reference separation. Common drift cancels.
	if (ref.guard && low < .10) {
		double v[3];
		mju_sub3(v, ref.p[3], ref.p[6]);
		double distance = mju_normalize3(v);
		// Each sole projects a heel and toe onto the reference separation axis.
		// The margin is the width of the two soles and 14 mm of clearance.
		double margin = 2 * R->edge + .014 * R->len;
		double moment[2][3];
		FOR (b, 2) {
			double dx[3], axis[3];
			Input rotation = ref.r[3 + 3 * b];
			int sign = 1 - 2 * b;
			mju_rotVecQuat(axis, (double[]){1, 0, 0}, rotation);
			double reach = sign * mju_dot3(axis, v);
			mju_rotVecQuat(dx, (double[]){reach > 0 ? R->heel : R->toe, 0, -.685 * R->depth}, rotation);
			margin -= sign * mju_dot3(dx, v);
			mju_cross(moment[b], dx, v);
		}
		double gap = fmin(.94 * distance, margin);
		row j = {0};
		j[B] = gap - distance;
		FOR (k, 3) {
			add(j, v[k], n->feet[1][k]);
			add(j, -v[k], n->feet[0][k]);
		}
		FOR (b, 2)
			FOR (k, 3)
				add(j, (2 * b - 1) * moment[b][k], n->feet[b][3 + k]);
		double rate = 0;
		RANGE (k, 6, V)
			rate += j[k] * n->v[k];
		j[B] += .014 * fmax(0, rate);
		if (j[B] > 0 && gap >= .06 * R->len) cost(P, j, 6800 * area, V);
	}
	// Approximate horizontal capture error including angular momentum
	// around the center of mass. Increase its weight at the horizon.
	FOR (k, 2) {
		Input J = map->J[k], L = map->L[1 - k];
		row j = {0};
		// Share the current tangent map between capture feedback and reference momentum.
		double base = ref.icp[k] + ref.drift[k] - ref.home[k];
		FOR (i, V) {
			double spin = (1 - 2 * k) * L[i];
			base += J[i] * x[i] - ref.gamma * (J[i] + spin / R->mh) * ref.v[i];
			j[i] = J[i];
			j[i + V] = K[15] * (J[i] + spin / K[16]);
			j[B] += j[i] * x[i] + j[i + V] * x[i + V];
		}
		j[B] -= ref.gain * base;
		FOR (b, 2)
			add(j, -K[13] * ref.locked[b], n->feet[b][k]);
		cost(P, j, K[last ? 11 : 12] * (1 - .73 * low), B);
	}
	return 1;
}

// Replay the estimated queue delay, including computation. The first command fills the queue.
static int replay(mjModel *m, mjData *d, Body R, Input sent, int count, int lag, double stop_at) {
	if (count)
		FOR (k, lag) {
			if (cpu() > stop_at) return -1;
			int n = count - (lag - k + 3) / 4;
			mju_copy(d->ctrl, sent + NJ * (n < 0 ? 0 : n), NJ);
			if (!tick(m, d, R)) return 0;
		}
	return 1;
}

// --- Footstep plan -------------------------------------------------------------------------------------------------------
// Where the robot is off the reference, or the reference asks for more than friction gives, all goals have to move, and a foot
// on the floor cannot. Over the visible second, treat the robot as a pendulum above its centre of pressure and choose where
// the coming steps land and how the pressure moves inside the soles, so that the centre of mass meets the reference.
#ifndef STEP_Q
#define STEP_Q 1.
#endif
#ifndef STEP_V
#define STEP_V .02
#endif
#ifndef STEP_U
#define STEP_U .3
#endif
#ifndef STEP_F
#define STEP_F .5
#endif
#ifndef STEP_END
#define STEP_END 30.
#endif
#ifndef STEP_HARD
#define STEP_HARD 100.
#endif
#ifndef STEP_GRIP
#define STEP_GRIP .5
#endif
#ifndef STEP_LONG
#define STEP_LONG 1.
#endif
#ifndef STEP_WIDE
#define STEP_WIDE 1.
#endif
#ifndef STEP_GAP
#define STEP_GAP .15
#endif
#ifndef STEP_AIR
#define STEP_AIR .05
#endif
#ifndef STEP_FALL
#define STEP_FALL 1.
#endif
#ifndef STEP_REACH
#define STEP_REACH .12
#endif
#ifndef STEP_LOAD
#define STEP_LOAD -1
#endif
#ifndef STEP_RUSH
#define STEP_RUSH 2.
#endif
enum { BLOCKS = 25, LANDINGS = 6, VARS = BLOCKS + LANDINGS };
typedef struct { double body[51][2], foot[51][2][2]; } Shift; // offsets of all bodies and of the feet, per visible frame

static void mass_of(Plant m, mjData *e, Body R, Input q, Input v, Mass *a) {
	mju_copy(e->qpos, q, Q);
	mju_copy(e->qvel, v, V);
	momentum(m, e);
	mj_subtreeVel(m, e);
	mju_copy3(a->key, q);
	mju_copy3(a->c, e->subtree_com + 3);
	mju_copy3(a->v, e->subtree_linvel + 3);
	FOR (k, 2) a->v[k] += (1 - 2 * k) * e->subtree_angmom[3 + 1 - k] / R->mh;
}

// Solve A x = b, symmetric positive definite, in place.
static void settle(int n, double A[VARS][VARS], double *b) {
	FOR (j, n) {
		FOR (k, j) A[j][j] -= A[j][k] * A[j][k];
		A[j][j] = sqrt(fmax(A[j][j], 1e-9));
		RANGE (i, j + 1, n) {
			FOR (k, j) A[i][j] -= A[i][k] * A[j][k];
			A[i][j] /= A[j][j];
		}
	}
	FOR (i, n) {
		FOR (k, i) b[i] -= A[i][k] * b[k];
		b[i] /= A[i][i];
	}
	for (int i = n; i--;) {
		RANGE (k, i + 1, n) b[i] -= A[k][i] * b[k];
		b[i] /= A[i][i];
	}
}

// `d` is the robot at the arrival of the command, which belongs to frame `shift`; `e` is scratch.
static void footsteps(Plant m, mjData *d, mjData *e, Body R, Mass *cache, double mu, int shift, int len,
                      const double (*q)[Q], const double (*v)[V], const Positions *p, const Rotations *r, Shift *out) {
	FOR (i, len) {
		int j = i;
		while (j < 51 && j < i + 3 && memcmp(cache[j].key, q[i], sizeof cache->key)) j++;
		if (j < 51 && j < i + 3) cache[i] = cache[j];
		else mass_of(m, e, R, q[i], v[i], cache + i);
	}
	int n = len - 1 - shift;
	Mass now, *a = cache + shift;
	mass_of(m, e, R, d->qpos, d->qvel, &now);
	double first[2][2];
	// A foot of the robot that is in the air can only carry after it came down, whatever the reference does.
	int due[2];
	FOR (b, 2) {
		double clear = e->xpos[3 * R->foot[b] + 2] - R->depth - STEP_AIR * R->len;
		due[b] = clear > 0 ? 2 + (int)(clear / (STEP_FALL * DT)) : 0;
	}
	FOR (b, 2) FOR (k, 2) first[b][k] = e->xpos[3 * R->foot[b] + k] - p[shift][3 + 3 * b][k];
	// Which foot carries the reference, and the landing that it belongs to (-1: where the foot is now).
	double weight[51][2], w2[51];
	int step[51][2], down[51][2], landings = 0, at[LANDINGS], owner[LANDINGS];
	FOR (i, n + 1) {
		const Mass *x = a + (i > 2 ? i - 2 : 0), *y = a + (i + 2 < n ? i + 2 : n);
		double lift = n ? (y->v[2] - x->v[2]) / (DT * (y - x)) : 0;
		double sum = 0;
		FOR (b, 2) {
			int id = 3 + 3 * b, f = i + shift, g = mju_min(f + 1, len - 1), h = mju_max(f - 1, 0);
			double move = mju_dist3(p[g][id], p[h][id]) / mju_max(g - h, 1) / R->len;
			weight[i][b] = i < due[b] ? 0 : exp(-fmax(fx(R, p[f][id][2]) - .09, 0) / .035 - move / .0086);
		}
		double load = fmax(0, fmin(2.5, 1 + lift / 9.81));
		FOR (b, 2) {
			int was = i ? down[i - 1][b] : !due[b];
			down[i][b] = weight[i][b] > (was ? .06 : .14) && load > STEP_LOAD;
			step[i][b] = i ? step[i - 1][b] : -1;
			if (down[i][b] && !was && landings < LANDINGS) at[landings] = i, owner[landings] = b, step[i][b] = landings++;
			sum += weight[i][b];
		}
		FOR (b, 2) weight[i][b] /= fmax(sum, 1e-3);
		w2[i] = R->w2 * load * unit(sum * 4);
	}
	int soonest[2] = {-1, -1};
	for (int j = landings; j--;) soonest[owner[j]] = j;
	// A foot that swings now belongs to its next landing only; its offset runs there in a straight line.
	int blocks = (n + 1) / 2, vars = blocks + landings;
	double length = fmax(fabs(R->x0), R->x1) * STEP_LONG;
	double plan[2][VARS];
	FOR (k, 2) {
		double G[52][VARS + 1], S[52][VARS + 1], Z[51][VARS + 1], nominal[BLOCKS] = {0}, bound[BLOCKS] = {0};
		int width = vars + 1;
		memset(G, 0, sizeof G), memset(S, 0, sizeof S), memset(Z, 0, sizeof Z);
		G[0][vars] = now.c[k], S[0][vars] = now.v[k];
		FOR (i, n) {
			int f = i + shift, c = i / 2;
			double center = 0, box = 0, sep = p[f][3][k] - p[f][6][k];
			FOR (b, 2) {
				double x[3], ax[3], ay[3];
				mju_rotVecQuat(x, (double[]){R->cx, 0, 0}, r[f][3 + 3 * b]);
				mju_rotVecQuat(ax, (double[]){1, 0, 0}, r[f][3 + 3 * b]);
				mju_rotVecQuat(ay, (double[]){0, 1, 0}, r[f][3 + 3 * b]);
				center += weight[i][b] * (p[f][3 + 3 * b][k] + x[k]);
				box += weight[i][b] * (fabs(ax[k]) * length + fabs(ay[k]) * R->hw * STEP_WIDE);
				if (step[i][b] >= 0) Z[i][blocks + step[i][b]] += weight[i][b];
				else center += weight[i][b] * first[b][k];
			}
			box += 2 * weight[i][0] * weight[i][1] * fabs(sep);
			// The pressure point that the reference itself needs.
			const Mass *x = a + (i > 2 ? i - 2 : 0), *y = a + (i + 2 < n ? i + 2 : n);
			double pull = (y->v[k] - x->v[k]) / (DT * (y - x));
			double own = center;
			FOR (b, 2) if (step[i][b] < 0) own -= weight[i][b] * first[b][k];
			double need = w2[i] > .2 * R->w2 ? clip(a[i].c[k] - pull / w2[i] - own, box) : 0;
			if (w2[i] < .2 * R->w2 && weight[i][0] + weight[i][1] < .5) center = a[i].c[k];
			nominal[c] += .5 * need, bound[c] += .5 * box;
			if (i == n - 1 && !(i & 1)) nominal[c] *= 2, bound[c] *= 2;
			Z[i][vars] = center;
			Z[i][c] += 1;
			FOR (j, width) {
				double acc = w2[i] * (G[i][j] - Z[i][j]);
				G[i + 1][j] = G[i][j] + DT * S[i][j] + .5 * DT * DT * acc;
				S[i + 1][j] = S[i][j] + DT * acc;
			}
		}
		double *z = plan[k];
		mju_zero(z, VARS);
		FOR (c, blocks) z[c] = nominal[c];
		double slope = sqrt(R->w2), reach = STEP_GRIP * mu * 9.81 / R->w2;
		double fixed[VARS][VARS] = {0}, push[VARS] = {0}, end[VARS + 1];
#define PULL(M, g, row, goal, w) do { double _w = (w), _e = (goal) - (row)[vars]; \
	FOR (_i, vars) if ((row)[_i]) { double _c = _w * (row)[_i]; (g)[_i] += _c * _e; FOR (_j, _i + 1) (M)[_i][_j] += _c * (row)[_j]; } } while (0)
		RANGE (i, 1, n + 1) {
			PULL(fixed, push, G[i], a[i].c[k], STEP_Q);
			PULL(fixed, push, S[i], a[i].v[k], STEP_V);
		}
		FOR (j, width) end[j] = G[n][j] + S[n][j] / slope;
		PULL(fixed, push, end, a[n].c[k] + a[n].v[k] / slope, STEP_END);
		FOR (c, blocks) fixed[c][c] += STEP_U, push[c] += STEP_U * nominal[c];
		FOR (j, landings) {
			int b = owner[j], i = blocks + j;
			double rush = j == soonest[b] ? STEP_RUSH * 25. / (at[j] * at[j] + 1.) : 0;
			fixed[i][i] += STEP_F + rush, push[i] += rush * first[b][k];
		}
		FOR (pass, 7) {
			double A[VARS][VARS], g[VARS];
			memcpy(A, fixed, sizeof A), memcpy(g, push, sizeof g);
			FOR (c, blocks) {
				double in = clip(z[c], bound[c]);
				if (z[c] != in) A[c][c] += STEP_HARD, g[c] += STEP_HARD * in;
			}
			// A leg reaches only so much farther from the centre of mass than in the reference.
			FOR (j, landings) {
				double far[VARS + 1], x;
				FOR (c, width) far[c] = -G[at[j]][c];
				far[blocks + j] += 1, far[vars] += a[at[j]].c[k];
				x = far[vars] + mju_dot(far, z, vars);
				if (fabs(x) > STEP_REACH * R->len) PULL(A, g, far, clip(x, STEP_REACH * R->len), STEP_HARD);
			}
			// Friction: the pressure point stays within a cone below the centre of mass.
			FOR (i, n) {
				if (w2[i] < .2 * R->w2) continue;
				double lean[VARS + 1], x;
				FOR (j, width) lean[j] = G[i][j] - Z[i][j];
				x = lean[vars] + mju_dot(lean, z, vars);
				if (fabs(x) > reach) PULL(A, g, lean, clip(x, reach), STEP_HARD * .1);
			}
			settle(vars, A, g);
			FOR (j, vars) z[j] = blend(z[j], g[j], pass ? .7 : 1);
		}
		FOR (i, n + 1) out->body[i + shift][k] = G[i][vars] + mju_dot(G[i], z, vars) - a[i].c[k];
	}
	// Keep a landing foot beside the other one.
	FOR (j, landings) {
		int f = at[j] + shift, b = owner[j], o = 3 + 3 * (1 - b), other = step[at[j]][1 - b];
		double side[3], gap = 0, own = 0;
		mju_rotVecQuat(side, (double[]){0, b ? -1 : 1, 0}, r[f][0]);
		double norm = hypot(side[0], side[1]) + 1e-6;
		FOR (k, 2) {
			double x = p[f][3 + 3 * b][k] - p[f][o][k];
			own += x * side[k] / norm;
			gap += (x + plan[k][blocks + j] - (other < 0 ? first[1 - b][k] : plan[k][blocks + other])) * side[k] / norm;
		}
		double more = fmin(own, STEP_GAP * R->len) - gap;
		if (more > 0) FOR (k, 2) plan[k][blocks + j] += more * side[k] / norm;
	}
	FOR (b, 2) {
		double from[2] = {first[b][0], first[b][1]};
		int begin = 0, next = 0;
		FOR (i, n + 1) {
			double *x = out->foot[i + shift][b];
			int mine = step[i][b];
			if (i && mine != step[i - 1][b]) {
				FOR (k, 2) from[k] = plan[k][blocks + mine];
				begin = i;
			}
			next = -1;
			FOR (j, landings) if (owner[j] == b && at[j] > i) { next = j; break; }
			mju_copy(x, from, 2);
			// Off the ground: run to the next landing.
			if (next >= 0) {
				int off = i;
				while (off > begin && !down[off - 1][b]) off--;
				if (!down[i][b]) {
					double s = (i - off + 0.) / mju_max(1, at[next] - off - 1);
					FOR (k, 2) x[k] = blend(from[k], plan[k][blocks + next], unit(s));
				}
			}
		}
	}
#ifdef STEP_TRACE
	fprintf(stderr, "PLAN com %.3f %.3f vel %.2f %.2f first L %.3f %.3f R %.3f %.3f mu %.2f\n", now.c[0] - a->c[0], now.c[1] - a->c[1], now.v[0] - a->v[0], now.v[1] - a->v[1],
	        first[0][0], first[0][1], first[1][0], first[1][1], mu);
	FOR (j, landings) fprintf(stderr, "  land %d foot %d at +%d shift %.3f %.3f\n", j, owner[j], at[j], plan[0][blocks + j], plan[1][blocks + j]);
	for (int i = 0; i <= n; i += 4) fprintf(stderr, "  +%2d body %.3f %.3f  L %.3f %.3f R %.3f %.3f  w %.2f %.2f w2 %.1f u %.3f %.3f\n", i, out->body[i + shift][0], out->body[i + shift][1], out->foot[i + shift][0][0], out->foot[i + shift][0][1],
	        out->foot[i + shift][1][0], out->foot[i + shift][1][1], weight[i][0], weight[i][1], w2[i], plan[0][i / 2], plan[1][i / 2]);
#endif
	FOR (i, shift) {
		mju_copy(out->body[i], out->body[shift], 2);
		mju_copy(*out->foot[i], *out->foot[shift], 4);
	}
}

// Keep observed and projected poses inside a margin from the joint stops.
static void bound(Plant m, Body R, double *pose, double *speed) {
	FOR (a, U) {
		int j = R->motor[a], kind = R->kind[j];
		double scale = kind == LEG ? .48 : kind == ARM ? .443 : .455;
		double x = pose[j + 7];
		pose[j + 7] -= stop(m, j, x, scale, 0);
		if (speed && stop(m, j, x, scale, 1e-12) * speed[j + 6] > 0) speed[j + 6] = 0;
	}
}

// The gains were fitted on the X2. Give each its unit: lengths scale with the legs,
// forces with the weight, the capture time with the pendulum's, m h with the robot's.
static void rescale(Body R, double *K) {
	double area = 1 / (R->len * R->len), time = R->tau / .26;
	K[0] *= area, K[1] *= area, K[8] *= area, K[9] *= area, K[11] *= area, K[12] *= area;
	K[15] *= time, K[18] *= time, K[16] *= R->mh / 30;
	K[17] *= R->len, K[32] *= R->len, K[33] *= R->len, K[35] *= R->len, K[36] *= R->len;
	K[26] *= R->mass, K[28] *= R->mass;
}

int run(mjModel *m, mjData *d, mjData *scratch, Body R, Work *work, double *out, double *sent, Input q, Input v, Input p,
        Input r, Input l, Input hand, int lag, int count, int len, int initial_len, double begin) {
	Node *plan = work->node;
	// Only the emergency return depends on the clock. Keep the last safe request.
	double stop_at = begin + .0155;
	m->opt.jacobian = mjJAC_SPARSE;
	m->opt.ls_iterations = 12;
	m->opt.disableflags |= mjDSBL_FRICTIONLOSS;
	// The planner can stop its approximate contact solves early.
	m->opt.iterations = 5;
	m->opt.disableflags |= mjDSBL_ISLAND | mjDSBL_MIDPHASE;
	double target[51][Q];
	Rotations rot[51];

	// Slots of the tracked bodies: base 0, hips 1 and 4, knees 2 and 5, ankles 3 and 6,
	// the other end of the waist 7, shoulders 8 and 11, elbows 9 and 12, wrists 10 and 13.
	// Persistent scalars: valid horizon, then gait and contact flags.
	double *mem = work->mem;
	if (cpu() > stop_at) goto late;
	// A growing queue raises uncertainty in the drive impulse. Allow
	// twelve commands for the effort reserve to reach its full value.
	int age = lag / 16 % 4;
	double weak = lag >= 64 ? .13 * unit((count - 2) / 12.) : 0;
	lag %= 16;
	double ratio = R->effort[R->motor[0]] * (1 - weak) / CAP(R->motor[0]);
	FOR (a, U) {
		int j = R->motor[a];
		KP(j) *= ratio;
		m->actuator_biasprm[10 * j + 1] = -KP(j);
		VBIAS(j) *= ratio;
		CAP(j) *= ratio;
		m->actuator_forcerange[2 * j] = -CAP(j);
	}

	// Dry friction of the joints, from the filter. Errors of the drive gains look like a little of it on a robot that has none.
	double dry = 0;
	FOR (j, R->legs) dry += m->dof_frictionloss[6 + R->motor[j]] / R->legs;
	mju_scl(m->dof_frictionloss + 6, m->dof_frictionloss + 6, unit((dry - DRAG_FROM) / DRAG_SPAN), NJ);
	// The estimator sets one coefficient for both feet.
	double mu = m->geom_friction[3 * R->sole];
	// Speeds and lengths of the reference in the X2's terms.
	double sl = 1 / R->len;
	int chest_z = 3 * R->ts + 2;

	lag = count < 2 || (count < 5 && lag < 3) ? (age ? 4 : 1) : lag;
	Input torso = r + 4 * R->ts;
	int known = len - 1; // the last visible frame
	int span = mju_min(len, 42);
	double slide = 0, peak = 0;
	int end = mju_min(13, len - 1);
	double duration = DT * mju_max(1, end), travel[2];
	FOR (k, 2)
		travel[k] = (q[end * Q + k] - q[k]) / duration;
	double horizontal = hypot(travel[0], travel[1]);
	double height = 0;
	FOR (i, len) {
		Input a = p + i * 42, w = v + i * V;
		double tilt = up(torso + i * 56), h = fmin(a[11], a[20]), chest = cx(R, a[chest_z]);
		double speed = hypot(w[0], w[1]);
		// A sliding support foot calls for braking.
		if (i < span) {
			Input feet = l + i * 42;
			slide += fmin(speed, fmin(mju_norm3(feet + 9), mju_norm3(feet + 18)));
		}
		if (i >= end) {
			Input t = q + i * Q, u = t - end * Q;
			peak = fmax(peak, hypot(t[0] - u[0], t[1] - u[1]) / duration);
		}
		height = fmax(height, h);
		// Require an upright peak with both feet high.
		if (i >= 14 && i + 1 < len && (!mem[7] || mem[7] < count - 18) && tilt > .66 && chest > 1.10 &&
		    a[chest_z] >= a[chest_z - 42] && a[chest_z] > a[chest_z + 42] && fx(R, h) > chest - .74 && speed * sl < 2.85) {
			mem[7] = count + i;
			mem[6] = atan2(q[6], q[3]);
		}
		if (tilt < -.5 && fmin(a[32], a[41]) * sl < .105 && fmax(a[11], a[20]) * sl > .98) mem[19] = count + 24;
	}
	int wheel = mem[19] > count;
	int shift = (lag + 2) / 4;
	// Sprint mode: reject infeasible acceleration, lower overflying feet
	Rates vel[51];
	Positions body[51];
	// Use a separate controller calibration in flight and on fast approaches.
	// Hold the faster calibration for up to 400 ms.
	double *mode = mem + 18;
	double fast = fmax((peak * sl - 1.65) / 0.85, (fx(R, height) - 0.185) / .14);
	*mode = wheel ? 0 : MODE_MAX * unit(fmax(fast, *mode - .05));
	double start = hx(R, hips((const double (*)[3])p));
#ifndef LOW_AT
#define LOW_AT .45
#endif
#ifndef LOW_SPAN
#define LOW_SPAN .16
#endif
	double low = unit((LOW_AT - start) / LOW_SPAN);
	*mode *= 1. - low;
	int guard = !wheel;
	double standing = guard * (1 - low);
	double air = standing * unit((fx(R, height) - .15) / .10);
	double K[41], calm = unit((1.28 - peak * sl) / .6);
	FOR (j, 41) {
		double a = reference_gain[j] * (j < 38 ? 1 : calm);
		K[j] = blend(a, fast_gain[j], *mode) * (j < 38 ? 1 : 1 - low);
	}
	// Refitted on BONES motions by a random design over all gains at once (s2), as factors on the values above.
	static const double refit[41] = {[0] = 1.254, [3] = 1.35, [5] = 1.202, [6] = .741, [7] = 1.189, [9] = .802, [10] = 1.177,
	                                 [11] = .818, [13] = 1.35, [14] = .769, [16] = 1.35, [20] = .782, [21] = .862, [22] = .796,
	                                 [28] = .741, [29] = 1.35, [30] = 1.26, [38] = .741};
	FOR (j, 41) if (refit[j]) K[j] *= refit[j];
	GM
	K[17] *= K_REACH, K[18] *= K_KICK;
	K[39] += .036 + .075 * *mode;
	// Delayed upright feedback corrections in parts per 256.
	double scale = standing * unit((lag + age - 2) * .24);
	static const signed char correction[41] = {0,   -25, 18, -30, 19,  0,  -21, 63, -8, 0, 0,   6,  -56, 47,
	                                           -13, -26, 0,  0,   15,  21, 0,   11, 0,  0, -18, 0,  14,  0,
	                                           1,   0,   0,  -1,  -10, 17, 0,   0,  0,  0, 0,   46, 0};
	FOR (k, 41)
		K[k] *= 1 + scale * (correction[k] / 256.);
	rescale(R, K);
	double run = unit((horizontal - K[35]) / K[36]);
	run *= RUN_MAX;
	if (wheel || peak * sl < 1.50) run = 0;
	if (!count) {
		mem[23] = horizontal * sl > 1.4 && slide * sl > .65 * span;
		if (guard && start > .5) {
			mem[24] = hypot(v[0], v[1]) * sl < .22 && peak * sl < .3;
			if (len > 1) mem[4] = unit((hypot(v[0] - travel[0], v[1] - travel[1]) * sl - .25) * 5);
		}
	}
	mem[22] = guard ? unit(fmax(mem[22] - .02, (slide * sl / span - .35) / .34)) : 0;
	if (mem[23]) mem[22] *= unit((count - 28) / 32.);
	double brake = mem[22] * (1 - low) * (.5 + .5 * unit((.74 - mu) * 4)) * BRAKE_MAX;
	// On a near-stationary start, briefly aim for a low stance on both feet.
	if (mem[24] && guard) brake = fmax(brake, unit((28 - count) / 12.));
	// Accept the impulse that can be generated over roughly half a stance.
	double slip = standing * unit((.54 - mu) * 5) * unit((count - 10) * .1) * SLIP_MAX;
	int left = mem[7] - count;
#ifndef GLIDE
#define GLIDE 1
#endif
#ifndef GLIDE_BODY
#define GLIDE_BODY .835
#endif
#ifndef GLIDE_FAR
#define GLIDE_FAR 1
#endif
#ifndef GLIDE_LOW
#define GLIDE_LOW 1
#endif
#ifndef GLIDE_FEET
#define GLIDE_FEET .7
#endif
	int glide = GLIDE && guard && low == 0 && len > 4 + shift;
	if (glide) run = brake = slip = mem[4] = 0;
	int leap = LEAP_ON && !glide && guard && mem[7] && left <= 39 && left >= -24 && cx(R, p[chest_z]) > .65 && len > 1;
	Ref view[H + 1];
	float tilt[H + 1][3][B+1];

	int ok = replay(m, d, R, sent, count, age + lag, stop_at);
	if (ok < 0) goto late;
	if (!ok) return -89;
	Shift move = {0};
	if (glide) footsteps(m, d, scratch, R, work->mass, mu, shift, len, (const double (*)[Q])q, (const double (*)[V])v,
	                     (const Positions *)p, (const Rotations *)r, &move);
	if (glide) {
		double most = 0;
		FOR (i, len) most = fmax(most, hypot(move.body[i][0], move.body[i][1]));
		double more = GLIDE_FAR * unit((most - .1) / .2);
		double stand = 1;
		FOR (i, len) FOR (k, 2) {
			if (GLIDE_LOW && !k) stand = fmin(stand, 1 - low_support(R, ((const Positions *)p)[i], ((const Rotations *)r)[i]));
			move.body[i][k] *= stand * blend(GLIDE_BODY, 1, more);
			FOR (b, 2) move.foot[i][b][k] *= stand * blend(GLIDE_FEET, 1, more);
		}
	}

	// Convert support drift into a bounded translation and a stance regularization.
	{
		double load = leap ? 1 : brake, weight = fmax(slip, fmax(run, load));
		int z = len - 1;
		double pace = leap ? 0 : unit((horizontal * sl - .45) * 1.8) * unit((count - 26) * .06);
		// Match momentum while the feet can still supply horizontal force.
		// The current horizontal speed is the COM velocity while loading, the base's otherwise.
		int push = z && weight > .001 && !leap;
		if (push) momentum(m, d);
		Input current = push ? d->subtree_linvel + 3 : d->qvel;
		double pull[2];
		// Project the future heading through a second stance. Ignore reversals near rest.
		int second = mju_min(2 * end, z);
		double omega = 0, forward = 0;
		if (second > end + 4) {
			double h = DT * (second - end), x = (q[second * Q] - q[end * Q]) / h,
			       y = (q[second * Q + 1] - q[end * Q + 1]) / h;
			double norm = (horizontal + .05 * R->len) * (hypot(x, y) + .05 * R->len);
			omega = (travel[0] * y - travel[1] * x) / (.5 * (duration + h) * norm);
			forward = (travel[0] * x + travel[1] * y) / norm;
		}
		double capacity = .64 * mu * 9.81;
		double turn = horizontal * fabs(omega);
		double margin = unit((capacity - turn) / capacity) * unit(2 * forward);
		K[31] += .17 * run * pace * margin;
		FOR (k, 2)
			pull[k] = blend(K[31] * travel[k], pace * clip(.84 * travel[k], 1.35 * R->len), brake) +
			          .32 * clip(1.4 * (q[k] - d->qpos[k]), R->len) - current[k];
		double demand = mju_norm(pull, 2), budget = .13 * 9.81 * mu;
		slip *= unit((demand - .4 * budget) * 4);
		weight = fmax(slip, fmax(run, load));
		int edit = z && (weight > .001 || glide);
		double fraction = budget / fmax(budget, demand);
		FOR (k, 2)
			travel[k] = leap ? clip(.72 * current[k], 1.2 * R->len)
			                 : current[k] + blend(clip(pull[k], K[32]), fraction * pull[k], slip);
		if (initial_len <= 11 && z && guard) len = mju_max(30, len);
		FOR (i, len) {
			int j = mju_min(i, z);
			double *x = target[i];
			mju_copy(x, q + j * Q, Q);
			mju_copy(*rot[i], r + 56 * j, 56);
			mju_copy(*body[i], p + 42 * j, 42);
			if (i > z) {
				// A decaying motion drifts by at most about 65 ms of the last observed velocity.
				double f = 1 - exp((z - i) * DT / .075);
				mj_integratePos(m, x, v + z * V, .0654 * f);
				mju_addToScl(*body[i], l + z * 42, .0654 * f, 42);
				FOR (k, 2)
					x[k] = blend(q[k], q[z * Q + k], (double)i / z);
				mju_copy3(body[i][0], x);
				FOR (b, 2) {
					double *foot = body[i][3 + 3 * b];
					double h = p[z * 42 + 11 + b * 9];
					foot[2] = blend(h, R->depth, f);
					// Transport the swing ankle with the base after the visible reference.
					double free = unit((fx(R, h) - .076) / .083);
					FOR (k, 2)
						foot[k] += free * ((x[k] - q[z * Q + k]) - .0654 * f * v[z * V + k]);
				}
			}
			bound(m, R, x, NULL);
			if (!edit) continue;
			if (glide) {
				FOR (k, 2) {
					x[k] += move.body[j][k];
					FOR (b, 14) body[i][b][k] += b == 3 || b == 6 ? move.foot[j][b / 3 - 1][k] : move.body[j][k];
				}
				continue;
			}
			// Hip height in the X2's terms, knee flexion, ankle extension, ballistic rise.
			double reach = .627, knee = .67, toe = 0, lift = 0, load_leg = .7 * brake;
			if (leap) {
				double t = DT * abs(i - left), u = t - .26, h = unit(1 - u / .125), rise = unit((u - .125) / .19);
				reach = .515 + .155 * h * h + .12 * rise;
				lift = 4.905 * fmax(0, .26 * .26 - t * t) + .05 * h * R->len;
				knee = 1.62 - 1.26 * h - .9 * rise + .35 * unit(-u / .105);
				toe = .51 * unit(1 - fabs(u) / .092);
				load_leg = 1;
				// Upright on the stored heading, legs and waist straight, arms swinging.
				mju_zero(x + 3, 4);
				x[3] = cos(mem[6]);
				x[6] = sin(mem[6]);
				FOR (a, NJ)
					if (R->kind[a] <= WAIST) x[7 + a] = 0;
				double swing = .65 - 1.95 * unit((.42 - t) / .178) + 1.35 * unit((.215 - t) / .17);
				FOR (b, 2)
					if (R->shoulder[b] >= 0) x[7 + R->shoulder[b]] = R->sign_shoulder[b] * swing;
			}
			// Blend toward the same symmetric stance during loading and landing: the hip
			// takes the share of the knee's flexion that keeps the ankle below it.
			double pose[NJ] = {0};
			FOR (b, 2) {
				if (R->hip[b] >= 0) pose[R->hip[b]] = R->sign_hip[b] * (-R->thigh * knee);
				if (R->knee[b] >= 0) pose[R->knee[b]] = R->sign_knee[b] * knee;
				int a = R->ankle[b];
				if (a < 0) continue;
				Input range = m->jnt_range + 2 * (a + 1);
				double angle = toe - (1 - R->thigh) * knee;
				pose[a] = R->sign_ankle[b] > 0 ? fmax(range[0] + .033, angle) : fmin(range[1] - .033, -angle);
			}
			FOR (a, NJ)
				if (R->kind[a] == LEG) x[7 + a] += load_leg * (pose[a] - x[7 + a]);
			double hip = hips(body[i]), was = x[2];
			double rise = hip_height(R, reach) + lift - hip;
			x[2] += leap ? R->base_z - R->hip_z + rise + hip - x[2] : load_leg * clip(rise, .08 * R->len);
			body[i][1][2] += x[2] - was;
			body[i][4][2] += x[2] - was;
			FOR (k, 2) {
				double delta = weight * ((leap ? d->qpos : q)[k] + DT * i * travel[k] - x[k]);
				x[k] += delta;
				FOR (b, 14)
					body[i][b][k] += delta;
				x[k + 4] *= 1 - .48 * brake;
			}
			mju_normalize4(x + 3);
			double frame[9];
			mju_quat2Mat(frame, x + 3);
			double split[3];
			mju_sub3(split, body[i][3], body[i][6]);
			FOR (b, 2) {
				int id = 3 + 3 * b, side = 1 - 2 * b;
				double *foot = body[i][id];
				FOR (k, 2) {
					double width = (leap ? 1.0667 : 1) * R->width * frame[3 * k + 1];
					width += clip(.29 * pace * (split[k] - 2 * width), .18 * R->len);
					foot[k] += load * (x[k] + side * width + (R->hip_x - leap * .022 * R->len) * frame[3 * k] - foot[k]);
				}
				foot[2] -= run * K[33];
				foot[2] += load * (R->depth + lift + .09 * R->len * pace * unit(4 * side * split[2] * sl) - foot[2]);
				if (leap) mju_copy4(rot[i][id], x + 3);
			}
			mju_copy3(body[i][0], x);
		}
		if (edit || len > z + 1)
			FOR (i, len) {
				// Unused rows affect neither support nor the clipped stage goals.
				if (i > H + shift && i + 1 < len) continue;
				int lo = i ? i - 1 : 0, hi = mju_min(i + 1, len - 1);
				mj_differentiatePos(m, vel[i], DT * (hi - lo), target[lo], target[hi]);
				if (i > z)
					bound(m, R, target[i], vel[i]);
				else if (leap)
					// The arms keep their reference rates apart from the swing.
					FOR (a, NJ)
						if (R->kind[a] >= ARM && a != R->shoulder[0] && a != R->shoulder[1])
							vel[i][6 + a] = v[i * V + 6 + a];
			}
		else
			mju_copy(*vel, v, V * len);
	}
	double drift[2] = {0}, response[2] = {0}, off[2];
	FOR (k, 2) off[k] = d->qpos[k] - target[shift < len ? shift : len - 1][k];
	Support support_at[51];
	support(R, body, rot, vel, air, support_at, len);
	// Build only the goals that the forward sweep actually reaches.
	double danger = 0;
	// Limit tangential force at the estimated grip with a small allowance near slip.
	double grip = blend(K[27], mu, K[38]);
	if (guard && low < .10) grip = fmin(grip, GRIP * mu);
	int sub = 4, horizon = wheel ? 20 : HORIZON;
	if (guard && low_support(R, body[0], rot[0]) > .12) horizon = mju_max(19, HORIZON);
	int warm = count ? mem[2] - 1 : 0;
	double dt = m->opt.timestep, relax = 0;
	double *trim = mem + 26; // slow correction of the palms' goals in the world: what the other terms and the model leave over
	if (TRIM_RATE) {
		mj_kinematics(m, d);
		FOR (b, 2) {
			int id = R->track[10 + 3 * b], at = shift < known ? shift : known;
			double point[3], want[3];
			mju_mulMatVec3(point, d->xmat + 9 * id, PALM[b]);
			mju_addTo3(point, d->xpos + 3 * id);
			mju_rotVecQuat(want, PALM[b], r + 56 * at + 4 * (10 + 3 * b));
			mju_addTo3(want, p + 42 * at + 3 * (10 + 3 * b));
			FOR (k, 3) {
				double *t = trim + 3 * b + k;
				*t = clip(TRIM_KEEP * *t - TRIM_RATE * (1 - mem[10]) * clip(point[k] - want[k], .05), TRIM_MAX);
			}
		}
	}
	// How much the robot was shaken lately: its capture point's error by speed, in the X2's metres. Then balance comes before place.
	{
		double e[2];
		FOR (k, 2) e[k] = R->tau * (d->qvel[k] - vel[shift < len ? shift : len - 1][k]) / R->len;
		mem[10] = fmax(mem[10] - SHAKE_FADE, unit((hypot(e[0], e[1]) - SHAKE_AT) / SHAKE_SPAN));
	}
	double q0[Q], v0[V], warm0[V];
	mju_copy(q0, d->qpos, Q), mju_copy(v0, d->qvel, V), mju_copy(warm0, d->qacc_warmstart, V);
	int reach = horizon;
	FOR (sweep, SWEEPS) {
	if (sweep) {
		mju_copy(d->qpos, q0, Q), mju_copy(d->qvel, v0, V), mju_copy(d->qacc_warmstart, warm0, V);
		warm = horizon, horizon = reach;
	}
	FOR (i, horizon + 1) {
		Node *n = plan + i;
		int step = i + shift, t = mju_min(step, len - 1);
		Ref goal = {.q = target[t], .v = vel[t], .p = body[t], .r = rot[t], .guard = guard, .wheel = wheel};
		goal.calm = 1 - mem[10];
		if (wheel && cx(R, goal.p[R->ts][2]) < .78) {
			goal.low = .5;
			mju_copy(goal.drift, drift, 2);
		} else {
			double floor = goal.low = low_support(R, goal.p, goal.r);
			if (floor < 1 && t < len - 1) {
				Support a = support_at[t];
				goal.gamma = a.gamma;
				goal.gain = K[14] * (1 - floor) * (1 - K[34] * run);
				FOR (k, 2) {
					goal.icp[k] = a.point[k];
					double plant = unit((.20 - fx(R, goal.p[3 + 3 * k][2])) * 9);
					goal.locked[k] = blend(a.locked[k], plant, .32 * run);
				}
			}
			FOR (k, 2) {
				goal.drift[k] = drift[k] - response[k] * floor;
				// The base goes home farther than the feet can: what the soles allow is the capture term's matter.
				goal.home[k] = (1 - floor) * (clip(off[k], HOME_REACH * R->len) - clip(off[k], K[17]));
				// Carry the last pose forward, retaining the last support.
				if (step >= len) {
					goal.drift[k] += .5 * DT * (step - t) * (vel[t][k] + vel[len / 2][k]);
					if (t) goal.locked[k] = .65 * support_at[t - 1].weight[k];
				}
			}
		}
		if (!i) {
			// Slow support motion tolerates a coarser step.
			sub = goal.low > .35 ? 2 : 4;
			relax = RELAX + .18 * goal.low;
			m->opt.timestep = DT / sub;
		}
		goal.prev = i ? n[-1].u : count ? sent + NJ * (count - 1) : NULL;
		Node *prev = i < warm ? n + !sweep : NULL;
		row x = {0};
		if (prev) error(m, x, prev->q, prev->v, d->qpos, d->qvel);
		mju_copy(n->q, d->qpos, Q);
		mju_copy(n->v, d->qvel, V);
		FOR (a, U) {
			int j = R->motor[a], kind = R->kind[j];
			double u0 = goal.q[7 + j] - VBIAS(j) / KP(j) * goal.v[6 + j];
			n->desired[a] = u0;
			if (!prev) n->u[j] = u0;
			if (prev) {
				float z = relax * prev->F[a][B];
				FOR (k, B)
					z += x[k] * prev->F[a][k];
				double max = kind == LEG ? K[25] : kind == WAIST_YAW ? .9 : kind == WAIST ? .24 : wheel ? 1.71 : .72;
				n->u[j] = u0 + clip(prev->u[j] - u0 + clip(z, K[24]), max);
			}
		}
		if (cpu() > stop_at) goto late;
		int exact = !i || (wheel && i == 1);
		if (i < horizon && !advance(m, d, R, n, K, exact, wheel, grip, i % 5 == 0)) {
			if (!i || exact) goto failed;
			horizon = i;
		}
		if (i == horizon) {
			geometry(m, d);
			mj_jacSubtreeCom(m, d, *n->J, 1);
			mj_angmomMat(m, d, *n->L, 1);
		}
		// The first stage already has the base and momentum maps at command arrival.
		if (!i)
			FOR (k, 2) {
				double dx = n->q[k] - goal.q[k], speed = 0;
				FOR (j, V)
					speed += (n->J[k][j] + (1 - 2 * k) * n->L[1 - k][j] / K[16]) * (n->v[j] - goal.v[j]);
				double reach = clip(dx, K[17]), kick = K[18] * speed - reach;
				response[k] = kick + clip(dx, (guard ? .22 : .15) * R->len);
				drift[k] = dx + kick + .72 * slip * reach +
				           mem[4] * unit((24 - count) / 12.) * (reach + clip(.18 * R->tau / .26 * speed, .18 * R->len));
			}
		if (i) {
			// Calculate each body map once at stage entry, including both ankle maps.
			double align[4], inv[4];
			if (goal.low) {
				mju_negQuat(inv, goal.r[0]);
				mju_mulQuat(align, d->xquat + 4, inv);
			}
			if (goal.low && guard) {
				// Gravity expressed in the torso frame constrains pitch
				// and roll even as limbs slide across the ground.
				double want[9], J[3][V];
				mju_quat2Mat(want, goal.r[R->ts]);
				mj_jacBody(m, d, NULL, *J, R->torso);
				goal.tilt = tilt[i];
				FOR (k, 3) {
					Input a = d->xmat + 9 * R->torso + k;
					FOR (j, V) tilt[i][k][j] = a[3] * J[0][j] - a[0] * J[1][j];
					tilt[i][k][B] = a[6] - want[k+6];
				}
			}
			// Hold the palms in the world. `hand` moves their goals against the sag that the EE delta shows. Of a base that is
			// farther off than PALM_REACH, the arms take over only that much.
			FOR (b, 2) {
				int id = R->track[10 + 3 * b], at = t < known ? t : known;
				Input rp = p + 42 * at + 3 * (10 + 3 * b), rq = r + 56 * at + 4 * (10 + 3 * b);
				double point[3], want[3], jac[6][V], turn[3], spin[3];
				mju_mulMatVec3(point, d->xmat + 9 * id, PALM[b]);
				mju_addTo3(point, d->xpos + 3 * id);
				mju_rotVecQuat(want, PALM[b], rq);
				mju_addTo3(want, rp);
				mj_jac(m, d, *jac, jac[3], point, id);
				mju_subQuat(turn, d->xquat + 4 * id, rq);
				mju_mulMatVec3(spin, d->xmat + 9 * id, turn);
				FOR (k, 3) {
					FOR (a, V) n->palm[b][3 + k][a] = jac[3 + k][a];
					n->palm[b][3 + k][B] = spin[k];
				}
				FOR (k, 3) {
					double gone = k < 2 ? off[k] + move.body[at][k] : 0, far = gone - clip(gone, PALM_REACH);
					FOR (a, V) n->palm[b][k][a] = jac[k][a];
					n->palm[b][k][B] = point[k] - want[k] - hand[3 * b + k] - trim[3 * b + k] - far;
				}
			}
			const int slot[] = {3, 6, 2, 5, 8, 9, 10, 11, 12, 13};
			FOR (b, goal.low ? 10 : 2) {
				int a = slot[b], id = R->track[a];
				Input point = d->xpos + 3 * id;
				double j[6][V], e[6], ang[3];
				mj_jacBody(m, d, *j, b < 2 ? j[3] : NULL, id);
				if (b < 2) {
					mju_sub3(e, point, goal.p[a]);
					mju_subFrom(e, goal.drift, 2);
					mju_subQuat(ang, d->xquat + 4 * id, goal.r[a]);
					mju_mulMatVec3(e + 3, d->xmat + 9 * id, ang);
					FOR (k, 6) {
						FOR (axis, V)
							n->feet[b][k][axis] = j[k][axis];
						n->feet[b][k][B] = e[k];
					}
				}
				if (goal.low) {
					mju_sub3(ang, goal.p[a], goal.p[0]);
					mju_rotVecQuat(e, ang, align);
					FOR (k, 3) {
						float *marker = n->marker[b][k];
						RANGE (axis, 6, V)
							marker[axis] = j[k][axis];
						marker[B] = point[k] - d->xpos[3 + k] - e[k];
					}
				}
			}
		}
		mju_subFrom(goal.icp, d->subtree_com + 3, 2);
		// Limit changes of motor target when the predicted torso motion
		// and recent corrections indicate loss of support.
		if (i == 5 && guard && view[0].low < .15) {
			double lean = fabs(d->xmat[9 * R->torso + 8] - up(goal.r[R->ts]));
			double drop = (goal.p[R->ts][2] - d->xpos[3 * R->torso + 2]) * sl;
			danger = unit((fmax(3.2 * lean, 10 * drop) - .34) * 2.6) * unit((mem[25] - .075) * 16);
		}
		view[i] = goal;
		if (exact)
			FOR (k, sub - 1) {
				if (cpu() > stop_at) goto late;
				if (!tick(m, d, R)) goto failed;
			}
	}
	if (!sweep) {
		K[24] *= 1 - .58 * danger;
		K[39] += .4 * danger;
	}
	mem[2] = horizon;
	_Alignas(64) row P[N];
	for (int i = horizon; i >= 0; i--) {
		if (cpu() > stop_at) goto late;
		int sample = (i + 2) / 5 * 5;
		if (sample > horizon || i == horizon) sample = horizon;
		if (!backward(m, R, plan + i, plan + sample, view[i], P, i == horizon, i, K)) goto failed;
	}
	// Repeat the sweep only if this one moved the plan (s2).
	double rms = 0;
	FOR (a, U) rms += plan->F[a][B] * plan->F[a][B];
	if (sqrt(rms / U) < RESWEEP) break;
	}
	m->opt.timestep = dt;
	double moved = 0;
	FOR (a, U) {
		int j = R->motor[a];
		double u = plan->u[j] + clip(relax * plan->F[a][B], K[24]);
		if (count) {
			double old = view[0].prev[j];
			// On broad support, center the command between the adjacent targets.
			double delta = clip(old - u, .5);
			double next = plan[1].u[j] + (horizon > 1 ? clip(relax * plan[1].F[a][B], K[24]) : 0);
			double rho = (R->kind[j] == LEG ? K[22] : K[23]) + .10 * view[0].low + .25 * brake;
			if (guard && view[0].low < .15) rho *= 1 - *mode;
			double w = guard ? unit((view[0].low - .1) * 1.25) : 0;
			u += rho * delta + w * ((.29 - rho) * delta + .31 * clip(next - u, .5));
		}
		// Brake before a projected joint stop at command arrival.
		double v0 = plan->v[j + 6], v1 = plan[1].v[j + 6], speed = .7 * v0 + .3 * v1;
		double z = blend(plan->q[j + 7] + .023 * v0, plan[1].q[j + 7] + .012 * v1, .36);
		u -= clip(5 * stop(m, j, z, .5, .019), .37);
		u -= .04 * clip(excess(R, speed, j, .85), 5);
		// Dry friction of the joint: what the drive needs on top to follow the planned speed.
		u += DRAG_FEED * m->dof_frictionloss[j + 6] * v1 / sqrt(v1 * v1 + DRAG_SOFT * DRAG_SOFT) / KP(j);
		out[j] = u;
		moved += (u - plan->u[j]) * (u - plan->u[j]);
	}
	mem[25] = guard ? .68 * mem[25] + .32 * sqrt(moved) / sqrt(U) : 0;
	return -1;
late:
	m->opt.timestep = .005;
	mem[2] = 0;
	return -90;
failed:
	m->opt.timestep = dt;
	return -89;
}
