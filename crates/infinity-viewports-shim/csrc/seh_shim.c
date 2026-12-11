/*
 * Copyright (c) 2026 Infinity Simulations LLC.
 * SPDX-License-Identifier: MIT
 */

/*
   we'll keep the shim minimal and as safe as possible here. Rust was giving me
   trouble catching Win32's structured exceptions so we can just wrap the call
   and report errors back to rust.
*/

#include <malloc.h>
#include <string.h>
#include <windows.h>

/*
   The last fault caught in an engine CALL (not a read or write): what it was
   and where, for the log. Calls are rare and serialised on the sim's update,
   so plain statics are enough; the Rust side reads them after a call fails.
*/
static volatile unsigned long g_fault_code = 0;
static void *volatile g_fault_address = 0;
static void *volatile g_fault_data = 0;

/*
   The filter of a guarded engine call. It takes every exception, on purpose.
   The call was made from our hook, which the sim reaches through a
   hand-written thunk with no unwind data: an exception let past this frame
   cannot be carried to anyone above it, whatever its kind, and ends the sim.
   Caught here, the Rust side stops calling the engine and the sim goes on.
*/
static int record_fault(EXCEPTION_POINTERS *ep) {
  if (ep && ep->ExceptionRecord) {
    EXCEPTION_RECORD *r = ep->ExceptionRecord;
    g_fault_code = r->ExceptionCode;
    g_fault_address = r->ExceptionAddress;
    /* Access violations carry the data address they touched. */
    g_fault_data = r->NumberParameters >= 2
                       ? (void *)r->ExceptionInformation[1]
                       : 0;
  }
  return EXCEPTION_EXECUTE_HANDLER;
}

/*
   Run in the handler of a guarded engine call. Returns the call's result, 0.

   A stack overflow used up the thread's guard page. The stack is unwound to
   this frame by now, but without the guard the sim's next deep call on this
   thread would be an access violation nothing can recover from, far from
   here. _resetstkoflw puts the guard back.
*/
static int fault_caught(void) {
  if (g_fault_code == EXCEPTION_STACK_OVERFLOW) {
    _resetstkoflw();
  }
  return 0;
}

/*
   A read or write through a bad pointer landed on a guard page: someone's
   one-shot alarm (a thread's stack growth, usually), which the touch just
   used up. Set it again for its owner.
*/
static void rearm_guard_page(const EXCEPTION_RECORD *r) {
  MEMORY_BASIC_INFORMATION page;
  DWORD old;
  void *touched;
  if (r->NumberParameters < 2) {
    return;
  }
  touched = (void *)r->ExceptionInformation[1];
  if (VirtualQuery(touched, &page, sizeof page) == 0) {
    return;
  }
  if (page.State != MEM_COMMIT || (page.Protect & PAGE_GUARD)) {
    return;
  }
  VirtualProtect(touched, 1, page.Protect | PAGE_GUARD, &old);
}

/*
   The filter of a guarded read or write. It takes what a bad pointer raises
   and nothing else: a copy of a few bytes has no other way to fail, so any
   other exception here is not ours to swallow.
*/
static int memory_fault(EXCEPTION_POINTERS *ep) {
  if (!ep || !ep->ExceptionRecord) {
    return EXCEPTION_CONTINUE_SEARCH;
  }
  switch (ep->ExceptionRecord->ExceptionCode) {
  case EXCEPTION_ACCESS_VIOLATION:
  case EXCEPTION_IN_PAGE_ERROR:
    return EXCEPTION_EXECUTE_HANDLER;
  case EXCEPTION_GUARD_PAGE:
    rearm_guard_page(ep->ExceptionRecord);
    return EXCEPTION_EXECUTE_HANDLER;
  default:
    return EXCEPTION_CONTINUE_SEARCH;
  }
}

void infinity_viewports_last_fault(unsigned long *code, void **address,
                                   void **data) {
  *code = g_fault_code;
  *address = g_fault_address;
  *data = g_fault_data;
}

int infinity_viewports_guarded_read(void *dst, const void *src, size_t len) {
  __try {
    memcpy(dst, src, len);
    return 1;
  } __except (memory_fault(GetExceptionInformation())) {
    return 0;
  }
}

int infinity_viewports_guarded_read_ptr(const void *src, void **out) {
  __try {
    *out = *(void *const *)src;
    return 1;
  } __except (memory_fault(GetExceptionInformation())) {
    return 0;
  }
}

int infinity_viewports_guarded_write(void *dst, const void *src, size_t len) {
  __try {
    memcpy(dst, src, len);
    return 1;
  } __except (memory_fault(GetExceptionInformation())) {
    return 0;
  }
}

int infinity_viewports_guarded_call2(void (*fn)(void *, void *), void *rcx,
                                     void *rdx) {
  __try {
    fn(rcx, rdx);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}

int infinity_viewports_guarded_call2_ret(unsigned long long (*fn)(void *,
                                                                  void *),
                                         void *rcx, void *rdx,
                                         unsigned long long *out) {
  __try {
    *out = fn(rcx, rdx);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}

int infinity_viewports_guarded_call1(void (*fn)(void *), void *rcx) {
  __try {
    fn(rcx);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}

int infinity_viewports_guarded_call1_ret(void *(*fn)(void *), void *rcx,
                                         void **out) {
  __try {
    *out = fn(rcx);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}

int infinity_viewports_guarded_activate(void (*fn)(void *, unsigned long long,
                                                   int),
                                        void *mgr, unsigned long long id,
                                        int open) {
  __try {
    fn(mgr, id, open);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}

int infinity_viewports_guarded_set_fov(void (*fn)(void *, float), void *camera,
                                       float fov) {
  __try {
    fn(camera, fov);
    return 1;
  } __except (record_fault(GetExceptionInformation())) {
    return fault_caught();
  }
}
