/*
 *	subsystem3.c
 *	Subsystem 3 -- consumer objects and tasks.
 */

#include "subsystem3.h"
#include "line_sensors.h"

EXPORT ID		mbx_samples;
EXPORT ID		mtx_stats;
EXPORT APP_STATS	app_stats;
#if defined(_PICO_RP2040_)
static ER line_sensor_prepare_error = E_OK;
#endif

EXPORT ER subsystem3_init(void)
{
	T_CMBX	cmbx = {0};
	T_CMTX	cmtx = {0};

	cmbx.mbxatr = TA_TFIFO | TA_MFIFO;
	mbx_samples = tk_cre_mbx(&cmbx);
	if (mbx_samples < E_OK) {
		return mbx_samples;
	}

	cmtx.mtxatr = TA_INHERIT;
	mtx_stats = tk_cre_mtx(&cmtx);
	if (mtx_stats < E_OK) {
		return mtx_stats;
	}

#if defined(_PICO_RP2040_)
	line_sensor_prepare_error = line_sensors_prepare();
	return line_sensor_prepare_error;
#else
	return E_OK;
#endif
}

EXPORT ER subsystem3_start(void)
{
	ID tid;

#if defined(_PICO_RP2040_)
	if (line_sensor_prepare_error < E_OK) {
		return line_sensor_prepare_error;
	}

	tid = app_start_task(line_sensors_task, S3_PRI_SENSOR, TP_PRC1,
			     "line_sensors");
	if (tid < E_OK) {
		return tid;
	}
#endif

	tid = app_start_task(consumer_task, S3_PRI_CONSUMER, TP_PRC1,
			     "consumer_task");
	return (tid < E_OK) ? tid : E_OK;
}
