#include "pogobase.h"
#include "runner.h"

typedef autotest_t USERDATA;
DECLARE_USERDATA(USERDATA);
REGISTER_USERDATA(USERDATA);

void user_init(void) {
    main_loop_hz = AUTOTEST_HZ;
    /* The hardware IR test owns the raw receive FIFO while it runs. */
    msg_tx_fn = NULL;
    msg_rx_fn = NULL;
    max_nb_processed_msg_per_tick = 0;
    autotest_init(mydata);
}

void user_step(void) {
    autotest_step(mydata);
}

int main(void) {
    pogobot_init();
#ifdef REAL_ROBOT
    /* A diagnostic flash save can exceed the timed controller's deadline.
     * Run our own paced loop, with exclusive access to the raw IR FIFO. */
    user_init();
    for (;;) {
        user_step();
        msleep(100);
    }
#else
    pogobot_start(user_init, user_step);
#endif
    return 0;
}
