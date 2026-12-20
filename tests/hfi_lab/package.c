// SPDX-License-Identifier: GPL-3.0-or-later
// The lib of the Saturation Detection package, built for the host from its
// code.c. Its VESC interface is a table of host functions, and LispBM
// values are cells of a small heap. The lib thread is called directly.
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#define IS_VESC_LIB
#include "vesc_c_if.h"
#include "package.h"

static vesc_c_if host_if;
static void *lib_arg;
#undef VESC_IF
#undef HEADER
#undef INIT_FUN
#undef INIT_START
#undef ARG
#define VESC_IF (&host_if)
#define HEADER
#define INIT_FUN static bool lib_init
#define INIT_START
#define ARG lib_arg
#include "code.c"

// The raw drive of the firmware, in foc_raw.c
bool foc_raw_info(foc_raw_info_t *info);
int foc_raw_start(foc_raw_cb_t cb, void *arg, float current);
bool foc_raw_set(float alpha, float beta, int flags);
int foc_raw_state(void);
void foc_raw_stop(void);

enum { SYM_NIL, SYM_TRUE, SYM_TERROR, SYM_EERROR, FIRST_CELL = 16, CELLS = 64 };

static struct {
	bool pair;
	float number;
	lbm_value car, cdr;
} heap[CELLS];
static unsigned used;

static struct {
	const char *name;
	extension_fptr fun;
} extensions[8];

static lbm_value enc_float(float f) {
	assert(used < CELLS);
	heap[used].pair = false;
	heap[used].number = f;
	return FIRST_CELL + used++;
}

static lbm_value cons(lbm_value car, lbm_value cdr) {
	assert(used < CELLS);
	heap[used].pair = true;
	heap[used].car = car;
	heap[used].cdr = cdr;
	return FIRST_CELL + used++;
}

static bool is_number(lbm_value v) {
	return v >= FIRST_CELL && v < FIRST_CELL + used && !heap[v - FIRST_CELL].pair;
}

static float dec_float(lbm_value v) {
	return is_number(v) ? heap[v - FIRST_CELL].number : 0.f;
}

static int32_t dec_i32(lbm_value v) {
	return (int32_t)dec_float(v);
}

static bool add_extension(char *name, extension_fptr fun) {
	for (unsigned i = 0; i < sizeof(extensions) / sizeof(extensions[0]); i++) {
		if (!extensions[i].name) {
			extensions[i].name = name;
			extensions[i].fun = fun;
			return true;
		}
	}
	return false;
}

static int set_error_reason(char *str) {
	(void)str;
	return 1;
}

static void (*lib_thread_fun)(void *);

static lib_thread spawn(void (*fun)(void *arg), size_t stack_size, const char *name, void *arg) {
	(void)stack_size;
	(void)name;
	(void)arg;
	lib_thread_fun = fun;
	return (lib_thread)&lib_thread_fun;
}

static void request_terminate(lib_thread thd) {
	(void)thd;
}

static bool should_terminate(void) {
	return false;
}

static mc_fault_code get_fault(void) {
	return (mc_fault_code)host_mc_get_fault();
}

bool pkg_load(void) {
	host_if = (vesc_c_if){
		.lbm_add_extension = add_extension,
		.lbm_set_error_reason = set_error_reason,
		.lbm_cons = cons,
		.lbm_enc_float = enc_float,
		.lbm_dec_as_float = dec_float,
		.lbm_dec_as_i32 = dec_i32,
		.lbm_is_number = is_number,
		.lbm_enc_sym_nil = SYM_NIL,
		.lbm_enc_sym_true = SYM_TRUE,
		.lbm_enc_sym_terror = SYM_TERROR,
		.lbm_enc_sym_eerror = SYM_EERROR,
		.sleep_ms = host_sleep_ms,
		.system_time = host_system_time,
		.malloc = malloc,
		.free = free,
		.spawn = spawn,
		.request_terminate = request_terminate,
		.should_terminate = should_terminate,
		.mc_get_fault = get_fault,
		.mc_get_rpm = host_mc_get_rpm,
		.mc_get_input_voltage_filtered = host_mc_get_input_voltage_filtered,
		.timeout_reset = host_timeout_reset,
		.foc_raw_info = foc_raw_info,
		.foc_raw_start = foc_raw_start,
		.foc_raw_set = foc_raw_set,
		.foc_raw_state = foc_raw_state,
		.foc_raw_stop = foc_raw_stop,
	};
	lib_info info = {0};
	if (!lib_init(&info) || !lib_thread_fun) {
		return false;
	}
	lib_arg = info.arg;
	return true;
}

static lbm_value call(const char *name, lbm_value *args, int n) {
	for (unsigned i = 0; i < sizeof(extensions) / sizeof(extensions[0]) && extensions[i].name; i++) {
		if (!strcmp(extensions[i].name, name)) {
			return extensions[i].fun(args, n);
		}
	}
	abort();
}

static int list(lbm_value v, float *out, int n) {
	int k = 0;
	if (!(v >= FIRST_CELL && heap[v - FIRST_CELL].pair)) {
		return -1;
	}
	for (; v != SYM_NIL; v = heap[v - FIRST_CELL].cdr) {
		assert(k < n && is_number(heap[v - FIRST_CELL].car));
		out[k++] = dec_float(heap[v - FIRST_CELL].car);
	}
	return k;
}

bool pkg_start(const float *args, int n) {
	lbm_value v[PKG_START_ARGS + 1];
	assert(n <= PKG_START_ARGS + 1);
	used = 0;
	for (int i = 0; i < n; i++) {
		v[i] = enc_float(args[i]);
	}
	return call("ext-cal-start", v, n) == SYM_TRUE;
}

// The UI calls these from its own thread, also while a sequence runs.
void pkg_stop(void) {
	assert(call("ext-cal-stop", NULL, 0) == SYM_TRUE);
}

void pkg_alive(void) {
	assert(call("ext-cal-alive", NULL, 0) == SYM_TRUE);
}

int pkg_state(float *v, int n) {
	used = 0;
	return list(call("ext-cal-state", NULL, 0), v, n);
}

int pkg_result(float *v, int n) {
	used = 0;
	return list(call("ext-cal-result", NULL, 0), v, n);
}

int pkg_point(int k, float *v, int n) {
	used = 0;
	lbm_value arg = enc_float(k);
	return list(call("ext-cal-point", &arg, 1), v, n);
}

// The body of thd
void pkg_thread(void) {
	data *d = lib_arg;
	if (d->state == STATE_START) {
		d->state = STATE_RUNNING;
		run(d);
	}
}

void pkg_view(pkg_view_t *v) {
	const data *d = lib_arg;
	*v = (pkg_view_t){.op = d->op, .mode = d->command.mode, .error = d->error, .brake_until = d->brake_until,
			.finish = d->finish, .id = d->command.id, .iq = d->command.iq, .current = d->cfg.current,
			.run = d->cfg.run, .angle = d->angle};
}

int pkg_mode(void) {
	return ((const data *)lib_arg)->command.mode;
}

float pkg_angle(void) {
	return ((const data *)lib_arg)->angle;
}

float pkg_reference_current(float amps) {
	return reference_current(amps);
}

static hfi_drive_t hold(hfi_fixture_t *f, void *pattern, int k) {
	(void)f;
	return (hfi_drive_t){.mode = k < *(int *)pattern ? HFI_FORCE : HFI_END};
}

bool pkg_sequence(int steps) {
	data *d = lib_arg;
	if (d->state == STATE_START) {
		d->state = STATE_RUNNING;
		d->error = 0;
		if (d->op != OP_LC_HFI || prepare(d)) {
			d->state = STATE_FAILED;
			return false;
		}
		d->fixture = (hfi_fixture_t){.state = &d->est, .cfg = &d->cfg, .execute = execute, .context = d,
				.scratch = d->mem.scratch};
	}
	assert(d->state == STATE_RUNNING);
	return execute(&d->fixture, hold, &steps);
}

void pkg_end(void) {
	data *d = lib_arg;
	d->code = d->error;
	d->state = d->error ? STATE_FAILED : STATE_DONE;
}
