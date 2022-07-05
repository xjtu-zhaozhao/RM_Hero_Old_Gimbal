#ifndef __DRIVER_HEAT_H
#define __DRIVER_HEAT_H

#include "sys.h"
extern u8 rank;
void heat_max_init(void);
void user_heat_rank_updated(void);
void BigGim_Heat_User_add(void);
void heat_update_calibration(void);
u8 BigGim_Heat_Judge_1(void);
u8 BigGim_Heat_Judge_2(void);
u8 BigGim_Heat_Judge_3(void);
float BigGim_Heat_Remain(void);
u8 BigGim_Heat_User_Judge(void);

#endif
