/* The Actuator Board accepts and confirms the launch that this board just admitted. */
static void actuator_board_confirms_locked(void *source)
{
    thread_comm_launch_ready_locked(*(const uint64_t *)source);
    if (!thread_comm_launch_confirmed_locked(*(const uint64_t *)source)) {
        thread_comm_launch_drop_locked(*(const uint64_t *)source); /* As launch_link.c does. */
        *(uint64_t *)source = 0U;
    }
}
static UINT confirmed_launch(UINT admitted, uint64_t source)
{
    if (admitted != TX_SUCCESS) return admitted;
    return thread_comm_launch_visit(actuator_board_confirms_locked, &source) && source ? TX_SUCCESS : TX_QUEUE_ERROR;
}
