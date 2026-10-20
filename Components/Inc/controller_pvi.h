#ifndef CONTROLLER_PVI_H_
#define CONTROLLER_PVI_H_

#include "controller_base.h"
#include "meas_provider.h"

typedef struct {
	float Kp, Kv, Ki;
	float out_limit;
	float integral_limit;
} PVIParams;

typedef struct {
	PVIParams params;
	float Ts;
	
	ctrl_ref_t  ref;
	ctrl_meas_t meas;
    
	float integral;
	float xerr_prev;
	float out;
	float u_scale;
	bool enabled;
	
	uint8_t reset_integral;
	
	MeasProvider *provider;
	uint8_t prefer_pull;
} PVI;

void pvi_init(
	PVI *p,
	PVIParams params,
	float Ts, float u_scale
);
	
Controller make_pvi(PVI *pvi);
	
void pvi_bind_provider(PVI *p, MeasProvider *prov, uint8_t prefer_pull);
	
static inline void pvi_set_params(PVI *p, const PVIParams params, int reset_integral) {
	if (!p) return ;
	p->params = params;
	if (reset_integral) p->reset_integral = 1;
}

/** @brief Convenience helper: perform a full PVI calculation step.
 * 
 * This sets the reference and measurement values, steps the PVI,
 * and returns the computed output.
 * 
 * WARNING: This function assumes the PVI is configured in a mode
 * consistent with the provided measurement and reference values.
 * DO NOT HAVE controller type CHECKS IN THIS FUNCTION FOR PERFORMANCE.
 */
static inline float pvi_calc(Controller *c, float pmeas, float vmeas, float pref, float vref) {
	if (!c || !c->ctx) return 0.0f;
	
	ctrl_meas_t m = { .x_meas = pmeas, .v_meas = vmeas, .mask = CTRL_MASK_X_MEAS | CTRL_MASK_V_MEAS };
	ctrl_ref_t  r = { .x_ref  = pref,  .v_ref  = vref,  .mask = CTRL_MASK_X_REF  | CTRL_MASK_V_REF };

	return controller_calc(c, &m, &r);
}

#endif

