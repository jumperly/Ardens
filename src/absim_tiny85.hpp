#include "absim.hpp"

namespace absim
{

// ATtiny85 blocks the ATtiny13A does not have (2586Q): Timer1 (section 12),
// its PLL clock (6.1.5, 12.3.9), the dead time generator (14), USI (15), the
// extended ADC (17) and the analog comparator (16). The shared tiny blocks
// (port B, INT0 and PCINT, Timer0, EEPROM, watchdog, sleep, CLKPR) live with
// the ATtiny13A code and read the chip's layout from tiny().
//
// Until these blocks are written their registers are plain storage: valid
// data addresses in data_address_valid() with no behaviour.

}
