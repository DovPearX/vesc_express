#include "hw_zegar.h"
#include "disp_gc9a01.h"
#include "lispif.h"

static lbm_value ext_disp_init(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);

	disp_gc9a01_init(DISP_SD0, DISP_CLK, DISP_CS, DISP_RESET, DISP_DC, 20);
	lbm_display_extensions_set_callbacks(
			disp_gc9a01_render_image,
			disp_gc9a01_clear,
			disp_gc9a01_reset);
	disp_gc9a01_reset();

	return ENC_SYM_TRUE;
}

static void load_extensions(bool main_found) {
	if (!main_found) {
		lbm_add_extension("disp-init", ext_disp_init);
	}
}

void hw_init(void) {
	lispif_add_ext_load_callback(load_extensions);
}
