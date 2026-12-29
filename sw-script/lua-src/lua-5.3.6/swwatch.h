/*
** stormworks-rs, not Lua's: how the server is told of what takes long inside
** one instruction or one call of a library (sw-script/src/lib.rs,
** 'library_steps').
*/

#ifndef swwatch_h
#define swwatch_h

#include "lua.h"
#include "lstate.h"

#if defined(_MSC_VER)
#define SW_THREAD	__declspec(thread)
#else
#define SW_THREAD	_Thread_local
#endif

/* Looks at the script's time, and may raise an error. */
extern void (*sw_lua_steps) (lua_State *L);

/* Whether that would: asked where an error cannot be raised. What is left
** undone then is of a script that ends before its next instruction. */
extern int (*sw_lua_over) (void);

/* The state whose code this thread runs (ldo.c). */
extern SW_THREAD lua_State *sw_lua_running;

/* A way of SW_FAR nodes and more through a table (ltable.c): the next look is
** not to wait for its hundred instructions, nor in a library for its thousand
** elements ('swfar' of the state). */
#define SW_FAR	1024
extern void sw_lua_far (size_t n);
#define sw_look(L) \
	{ if ((L)->swfar && sw_lua_steps) { (L)->swfar = 0; sw_lua_steps(L); } }

/* The parser runs no instructions, so no hook is called: 'n' steps of it.
** Each token counts for SW_TOKEN, the ways through its lists for what they
** are. (An error may be raised anywhere in it.) */
#define SW_TOKEN	64
#define SW_PARSED	0x4000
#define sw_parsed(ls,n) \
	{ if (((ls)->swsteps += (n)) >= SW_PARSED) { (ls)->swsteps = 0; \
	    (ls)->L->swfar = 0; if (sw_lua_steps) sw_lua_steps((ls)->L); } }

#endif
