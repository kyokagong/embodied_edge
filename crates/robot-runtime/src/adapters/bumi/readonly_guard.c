/* Bumi SDK 3.1.0 send barrier. Mode selection is suppressed; any application
 * DDS write terminates the bridge before the vendor writer can be called.
 * DDS discovery traffic is allowed. No original dds_write is ever resolved. */
#include <stdint.h>
#include <unistd.h>
static unsigned modes;
int bumi_guard_active(void) { return 0xB601; }
unsigned bumi_guard_mode_attempts(void) { return __atomic_load_n(&modes, __ATOMIC_SEQ_CST); }
unsigned bumi_guard_write_attempts(void) { return 0; }
void block_mode(void *, const void *) __asm__("_ZN6noetix10DDSWrapper15publishModeDataERKN12RobotSetMode7SetModeE");
void block_mode(void *a, const void *b) { (void)a; (void)b; __atomic_add_fetch(&modes, 1, __ATOMIC_SEQ_CST); }
void block_motor(void *, const void *) __asm__("_ZN6noetix10DDSWrapper19publishMotorCmdDataERKN13RobotMotorCmd13MotorCmdArrayE");
void block_motor(void *a,const void *b) { (void)a; (void)b; _exit(86); }
void block_control(void *, const void *) __asm__("_ZN6noetix10DDSWrapper21publishControlCmdDataERKN15RobotControlCmd10ControlCmdE");
void block_control(void *a,const void *b) { (void)a; (void)b; _exit(87); }
int32_t dds_write(int32_t a,const void *b) { (void)a; (void)b; _exit(88); }
int32_t dds_write_ts(int32_t a,const void *b,int64_t c) { (void)a; (void)b; (void)c; _exit(89); }
int32_t dds_writecdr(int32_t a,void *b) { (void)a; (void)b; _exit(90); }
