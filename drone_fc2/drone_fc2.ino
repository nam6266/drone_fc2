#include "EarlyInit.h"
#include "FlightController.h"

namespace
{
FlightController g_flightController;
}

void setup()
{
    g_flightController.begin();
}

void loop()
{
    g_flightController.loop();
}
