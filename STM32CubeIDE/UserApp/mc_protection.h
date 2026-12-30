/*
 * mc_protection.h
 *
 *  Created on: 2026年11月5日
 *      Author: user
 */

#ifndef APPLICATION_USER_MC_PROTECTION_H_
#define APPLICATION_USER_MC_PROTECTION_H_

void Motor_Overcurrent_Filter_Init_LL(void);
uint32_t Motor_SetOvercurrentThreshold_mV_LL(uint32_t trip_mV);
uint32_t Motor_SetOvercurrentBiasThreshold_LL(uint32_t zeroCurrentOffset16, uint32_t overcurrent_mA);

#endif /* APPLICATION_USER_MC_PROTECTION_H_ */
