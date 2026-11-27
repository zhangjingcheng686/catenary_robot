#define pdMS_TO_TICKS(value) (value)
#define configASSERT(value) do { if (!(value)) __builtin_trap(); } while (0)
