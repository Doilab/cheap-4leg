// host_stubs.h
//
// Stand-ins for the few ESP32 / FreeRTOS symbols that IK/CustomKickMovement.h
// touches (the spinlock used by CustomKickStore), so the maths compiles on a PC.
// Nothing else from the firmware is needed: no Arduino.h, no WiFi, no servos.
#ifndef HOST_STUBS_H
#define HOST_STUBS_H

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux)  ((void)(mux))

#endif
