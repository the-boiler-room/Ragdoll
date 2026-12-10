/* Quiet replacement for ODE's Windows error module. Link this object before
 * the static ODE archive; the upstream MessageBox-bearing object stays unused.
 * Dependency notices and unchanged source remain with the local dependency. */
#include <ode/error.h>
#include <stdio.h>
#include <stdlib.h>

static dMessageFunction *error_handler,*debug_handler,*message_handler;
void dSetErrorHandler(dMessageFunction *fn) { error_handler=fn; }
void dSetDebugHandler(dMessageFunction *fn) { debug_handler=fn; }
void dSetMessageHandler(dMessageFunction *fn) { message_handler=fn; }
dMessageFunction *dGetErrorHandler(void) { return error_handler; }
dMessageFunction *dGetDebugHandler(void) { return debug_handler; }
dMessageFunction *dGetMessageHandler(void) { return message_handler; }

static void report(dMessageFunction *handler,int number,const char *text,va_list arguments)
{
    if(handler) handler(number,text,arguments);
    else {
        fprintf(stderr,"ODE diagnostic %d: ",number);
        vfprintf(stderr,text,arguments);
        fputc('\n',stderr);
    }
    fflush(stderr);
}
void dError(int number,const char *text,...)
{
    va_list arguments; va_start(arguments,text); report(error_handler,number,text,arguments); va_end(arguments);
    exit(1);
}
void dDebug(int number,const char *text,...)
{
    va_list arguments; va_start(arguments,text); report(debug_handler,number,text,arguments); va_end(arguments);
    exit(1);
}
void dMessage(int number,const char *text,...)
{
    va_list arguments; va_start(arguments,text); report(message_handler,number,text,arguments); va_end(arguments);
}
