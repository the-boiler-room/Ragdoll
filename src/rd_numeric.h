/* Optional math owns a temporary binary64/nearest rounding environment.
 * Kingpin's normal frame loop deliberately sets x87 to 24-bit precision.
 * Preserve its setting, and all exception-mask settings, across this boundary. */
#ifndef KP_RD_NUMERIC_H
#define KP_RD_NUMERIC_H
#include <float.h>
#if defined(_MSC_VER) && defined(_M_IX86)
#if defined(_M_IX86_FP) && _M_IX86_FP >= 2
static unsigned int rd_numeric_begin(void) { return 0; }
static void rd_numeric_end(unsigned int saved) { (void)saved; }
#else
static unsigned int rd_numeric_begin(void)
{
    unsigned int saved=0,current=0;
    _controlfp_s(&saved,0,0);
    _controlfp_s(&current,_PC_53|_RC_NEAR,_MCW_PC|_MCW_RC);
    return saved;
}
static void rd_numeric_end(unsigned int saved)
{
    unsigned int current=0;
    _controlfp_s(&current,saved,_MCW_PC|_MCW_RC);
}
#endif
#else
#error The optional ragdoll numeric boundary is validated only for MSVC x86.
#endif
#endif
