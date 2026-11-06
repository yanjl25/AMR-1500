#include "watchdog_service.h"
#include "task_table.h"
#include <stdio.h>
int main(void){watchdog_service_init();for(unsigned i=0;i<AMR_WD_COUNT;i++)if(amr_wd_deadline_us((amr_wd_task_t)i))(void)watchdog_service_alive((amr_wd_task_t)i,1000000u);
int before=watchdog_service_check(1000000u);(void)watchdog_service_alive(AMR_WD_CANOPEN,1001000u);
int stale=watchdog_service_check(1000000u);unsigned late=watchdog_service_first_late(1000000u);int fresh=watchdog_service_check(1001000u);
printf("{\"before\":%d,\"stale_now_result\":%d,\"late_id\":%u,\"fresh_now_result\":%d,\"unhealthy\":%lu}\n",before,stale,late,fresh,(unsigned long)watchdog_service_unhealthy_count());return 0;}
