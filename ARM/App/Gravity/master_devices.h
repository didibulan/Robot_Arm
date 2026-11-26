//
// Created by didib on 2026/10/4.
//

#ifndef MINIARM_TEST_MASTER_DEVICES_H
#define MINIARM_TEST_MASTER_DEVICES_H
#include "master_gravity_sampling.h"
#include "master_gravity_compensation.h"
#include "referee_devices.h"

typedef struct {
    volatile uint32_t service_count;
    volatile uint32_t fdcan1_rx_count;
    volatile uint32_t fdcan2_rx_count;
    volatile uint32_t fdcan_other_rx_count;
    volatile uint32_t dji_yaw_rx_count;
    volatile uint32_t left_dji_yaw_rx_count;
    volatile uint32_t damiao_rx_count[MASTER_DM_COUNT];
    volatile uint32_t left_damiao_rx_count[MASTER_DM_COUNT];
    volatile uint32_t unknown_fdcan1_id;
    volatile uint32_t unknown_fdcan2_id;
    volatile uint32_t dji_zero_tx_count;
    volatile uint32_t dji_zero_tx_fail_count;
    volatile uint32_t left_dji_zero_tx_count;
    volatile uint32_t left_dji_zero_tx_fail_count;
    volatile uint32_t init_done;
} master_devices_debug_t;

void master_devices_service_2ms(void);
#endif //MINIARM_TEST_MASTER_DEVICES_H