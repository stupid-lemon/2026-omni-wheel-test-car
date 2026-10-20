#ifndef CONTROL_RUNTIME_H_
#define CONTROL_RUNTIME_H_

#include "controller_base.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "os.h"
#include "comm.h"

#define CTRL_TS_MS 2
#define CTRL_TS (CTRL_TS_MS*0.001f)

#define CTRL_BINDING_MAX 8

/** @brief Enumeration of supported output slot types. */
typedef enum {
	CTRL_SLOT_INT16, /**< Output is converted to int16_t with saturation */
	CTRL_SLOT_FLOAT, /**< Output remains as floating-point */
} CtrlSlotType;

/** @brief Single binding between a Controller and an output slot.
 *
 * The runtime stores an array of these bindings and writes each controller's
 * output into the provided `slot` every control step. The slot type determines
 * whether the output is converted to int16_t or written as a float.
 */
typedef struct {
	/** @brief Pointer to the controller instance to be stepped by the runtime.
	 *
	 * The runtime does not take ownership of the controller. The caller must
	 * ensure the controller instance remains valid for the lifetime of the
	 * binding.
	 */
	Controller *ctrl;

	/** @brief Positive bound applied to the floating-point controller output
	 *  before conversion and writing into `slot`.
	 */
	float out_limit;

	/** @brief Type of the output slot (int16 or float). */
	CtrlSlotType type;

	/** @brief Union of pointers to different output slot types.
	 *
	 * The actual pointer type used depends on the `type` field. Declared
	 * volatile because it may be read by other tasks or interrupt handlers.
	 */
	union {
		volatile int16_t *i16; /**< Pointer to int16_t slot (for motor currents) */
		volatile float   *f32; /**< Pointer to float slot */
	} slot;
} CtrlBinding;

/** @brief Control runtime container.
 *
 * Holds the controller registry and a fixed-size table of bindings.
 */
typedef struct {
	ControllerRegistry reg; /**< Controller registry used for stepping */
	CtrlBinding bindings[CTRL_BINDING_MAX]; /**< Binding table */
	uint8_t bind_count; /**< Number of active bindings in `bindings` */
} ControlRuntime;

/** @brief Initialize the control runtime.
 *
 * Must be called once at system startup before calling other runtime APIs.
 */
void control_runtime_init(void);

/** @brief Bind a Controller instance to an output slot.
 *
 * This function binds a controller to an output slot. The type parameter determines
 * whether the output is converted to int16_t with saturation (for motor currents)
 * or written as a floating-point value.
 *
 * @param c Pointer to a previously created Controller instance (must be non-null).
 * @param slot Pointer to the output location. Cast to (void*) when calling. The actual
 *             type should match the slot_type: int16_t* for CTRL_SLOT_INT16,
 *             float* for CTRL_SLOT_FLOAT.
 * @param out_limit Positive float bound used to clamp the controller's
 *                  floating-point output before writing.
 * @param slot_type Type of the output slot (CTRL_SLOT_INT16 or CTRL_SLOT_FLOAT).
 * @return true if binding and registration succeeded, false on invalid input,
 *         full binding table, or failed registration.
 */
bool control_runtime_bind(Controller *c, void *slot, float out_limit, CtrlSlotType slot_type);

/** @brief Bind a Controller instance to an int16_t output slot.
 *
 * This is a convenience wrapper around control_runtime_bind() for binding
 * to int16_t slots with saturation.
 */
bool control_runtime_bindi16(Controller *c, volatile int16_t *slot, float out_limit);

/** @brief Bind a Controller instance to a float output slot.
 *
 * This is a convenience wrapper around control_runtime_bind() for binding
 * to float slots.
 */
bool control_runtime_bindf32(Controller *c, volatile float *slot, float out_limit);

/** @brief Main periodic task entry for the control runtime.
 *
 * This function implements the infinite loop that steps all registered
 * controllers, writes outputs to their bound slots and triggers transmission
 * of motor current commands. It is intended to be run as a FreeRTOS task or
 * similar periodic thread.
 *
 * @param args Task argument (unused).
 */
void control_runtime_task(void *args);

#endif

