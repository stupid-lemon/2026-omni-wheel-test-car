#ifndef CONTROLLER_BASE_H_
#define CONTROLLER_BASE_H_

#include "control_utils.h"
#include "planner_base.h"

#define CONTROLLER_MAX 16

typedef struct ControllerVTable {
	/** @brief Set reference values (position/velocity) for the controller. */
	void (*set_reference)(void *ctx, const ctrl_ref_t *ref);
	/** @brief Provide measurement samples (position/velocity) to the controller. */
	void (*ingest_measurement)(void *ctx, const ctrl_meas_t *meas);
	/** @brief Advance the controller state by one step (called each control tick). */
	void (*step)(void *ctx);
	/** @brief Query the controller's current floating-point output. */
	float (*get_output)(void *ctx);

	/** @brief Reset internal controller state (integrators, filters, etc.). */
	void (*reset)(void *ctx);
	/** @brief Enable or disable the controller; implementation may start/stop internal logic. */
	void (*enable)(void *ctx, bool en);
} ControllerVTable;

typedef struct Controller{
	/** @brief Pointer to the controller virtual table (function pointers). */
	const ControllerVTable *vt;
	/** @brief Opaque pointer to controller-specific context/state. */
	void *ctx;
	/** @brief Whether the controller is enabled and should be stepped. */
	bool enabled;

	/** @brief Optional associated planner for generating references. */
	CtrlPlanner *planner;
	/** @brief Whether to use the associated planner to generate references. */
	bool use_planner;
} Controller;


typedef struct {
	/** @brief Fixed-size array of registered controller pointers. */
	Controller *list[CONTROLLER_MAX];
	/** @brief Number of controllers currently registered. */
	uint8_t count;
} ControllerRegistry;

/** @brief Initialize a ControllerRegistry structure.
 *
 * Sets `count` to zero and clears the internal list.
 */
void controller_registry_init(ControllerRegistry *r);

/** @brief Register a controller into the registry.
 *
 * @return true on success, false if the registry is full.
 */
bool controller_register(ControllerRegistry *r, Controller *c);

/** @brief Step all registered controllers that are enabled.
 *
 * This calls the `step` function from each Controller's vtable if present.
 */
void controller_step_all(ControllerRegistry *r);

/** @brief Reset all registered controllers by calling their `reset` vtable.
 */
void controller_reset_all(ControllerRegistry *r);

// helper functions

/** @brief Enable or disable a controller and notify its vtable. */
static inline void controller_enable(Controller *c, bool en) {
	if (!c) return;
	c->enabled = en;
	if (c->vt && c->vt->enable) c->vt->enable(c->ctx, en);
}

/** @brief Convenience helper: set only velocity reference on a controller. */
static inline void controller_set_vref(Controller *c, float vref) {
	if (!c) return ;
	ctrl_ref_t r = { .x_ref = 0.0f, .v_ref = vref, .mask = CTRL_MASK_V_REF };
	if (c->vt && c->vt->set_reference) c->vt->set_reference(c->ctx, &r);
}

/** @brief Convenience helper: set only position reference on a controller. */
static inline void controller_set_xref(Controller *c, float xref) {
	if (!c) return ;
	ctrl_ref_t r = { .x_ref = xref, .v_ref = 0.0f, .mask = CTRL_MASK_X_REF };
	if (c->vt && c->vt->set_reference) c->vt->set_reference(c->ctx, &r);
}

/** @brief Convenience helper: set both position and velocity references. */
static inline void controller_set_pvref(Controller *c, float pref, float vref) {
	if (!c) return ;
	ctrl_ref_t r = { .x_ref = pref, .v_ref = vref, .mask = CTRL_MASK_X_REF | CTRL_MASK_V_REF };
	if (c->vt && c->vt->set_reference) c->vt->set_reference(c->ctx, &r);
}



/** @brief Convenience helper: provide only a velocity measurement. */
static inline void controller_ingest_vmeas(Controller *c, float vmeas) {
	if (!c) return ;
	ctrl_meas_t m = { .x_meas = 0.0f, .v_meas = vmeas, .mask = CTRL_MASK_V_MEAS };
	if (c->vt && c->vt->ingest_measurement) c->vt->ingest_measurement(c->ctx, &m);
}

/** @brief Convenience helper: provide only a position measurement. */
static inline void controller_ingest_xmeas(Controller *c, float xmeas) {
	if (!c) return ;
	ctrl_meas_t m = { .x_meas = xmeas, .v_meas = 0.0f, .mask = CTRL_MASK_X_MEAS };
	if (c->vt && c->vt->ingest_measurement) c->vt->ingest_measurement(c->ctx, &m);
}

/** @brief Convenience helper: provide both position and velocity measurements. */
static inline void controller_ingest_pvmeas(Controller *c, float pmeas, float vmeas) {
	if (!c) return ;
	ctrl_meas_t m = { .x_meas = pmeas, .v_meas = vmeas, .mask = CTRL_MASK_X_MEAS | CTRL_MASK_V_MEAS };
	if (c->vt && c->vt->ingest_measurement) c->vt->ingest_measurement(c->ctx, &m);
}

/** @brief Convenience helper: perform a full controller calculation step.
 *
 * This sets the reference and measurement values, steps the controller,
 * and returns the computed output.
 */
static inline float controller_calc(Controller *c, ctrl_meas_t *meas, ctrl_ref_t *ref) {
	if (!c || !c->vt) return 0.0f;
	if (!c->vt->set_reference || !ref) return 0.0f;
	if (!c->vt->ingest_measurement || !meas) return 0.0f;
	if (!c->vt->step || !c->vt->get_output) return 0.0f;

	c->vt->set_reference(c->ctx, ref);
	c->vt->ingest_measurement(c->ctx, meas);
	c->vt->step(c->ctx);
	return c->vt->get_output(c->ctx);
}

/** @brief Enable or disable the associated planner for a controller. */
static inline void controller_enable_planner(Controller *c, bool en) {
	if (!c || !c->planner) return ;
	c->use_planner = en;
	planner_enable(c->planner, en);
}

/** @brief Attach a planner to a controller and optionally enable it. */
static inline void controller_attach_planner(Controller *c, CtrlPlanner *p, bool enable) {
	if (!c || !p) return ;
	c->planner = p;
	c->use_planner = enable;
	planner_enable(c->planner, enable);
}

/** @brief Detach the associated planner from a controller. */
static inline void controller_detach_planner(Controller *c) {
	if (!c || !c->planner) return ;
	if (c->planner) planner_enable(c->planner, false);
	c->planner = NULL;
	c->use_planner = false;
}

/** @brief Set a goal for the associated planner of a controller. */
static inline void controller_set_goal(Controller *c, const ctrl_goal_t *goal) {
	if (!c || !c->planner || !goal) return ;
	planner_set_goal(c->planner, goal);
}

/** @brief Convenience helper: set only velocity goal on the associated planner. */
static inline void controller_set_vgoal(Controller *c, float v_goal) {
	if (!c || !c->planner) return ;
	ctrl_goal_t goal = {
		.x_target = 0.0f,
		.v_target = v_goal,
		.v_max    = 0.0f,
		.a_max    = 0.0f,
		.j_max    = 0.0f,
		.t_total  = 0.0f,
		.mask     = CTRL_GOAL_V_TARGET,
	};
	planner_set_goal(c->planner, &goal);
}

/** @brief Convenience helper: set only position goal on the associated planner. */
static inline void controller_set_xgoal(Controller *c, float x_goal) {
	if (!c || !c->planner) return ;
	ctrl_goal_t goal = {
		.x_target = x_goal,
		.v_target = 0.0f,
		.v_max    = 0.0f,
		.a_max    = 0.0f,
		.j_max    = 0.0f,
		.t_total  = 0.0f,
		.mask     = CTRL_GOAL_X_TARGET,
	};
	planner_set_goal(c->planner, &goal);
}

/** @brief Convenience helper: set only velocity goal on the associated planner. */
static inline void controller_set_pvgoal(Controller *c, float x_goal, float v_goal) {
	if (!c || !c->planner) return ;
	ctrl_goal_t goal = {
		.x_target = x_goal,
		.v_target = v_goal,
		.v_max    = 0.0f,
		.a_max    = 0.0f,
		.j_max    = 0.0f,
		.t_total  = 0.0f,
		.mask     = CTRL_GOAL_X_TARGET | CTRL_GOAL_V_TARGET,
	};
	planner_set_goal(c->planner, &goal);
}

#endif // CONTROLLER_BASE_H_
