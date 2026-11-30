#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "musl_tsearch.h"
#include "profiler.h"
#include "symbols.h"

#define DEBUG           0

// Pop the call stack only when a return lands on a recorded return address;
// other RTS/RTLs (pushed-address dispatch) are treated as jumps
#define POPCHECK

// Constants for call based profiling
// (6502 stack can only hold 128 addresses)
#define CALL_STACK_SIZE 128

static cpu_emulator_t *my_em;

typedef struct call_stack {
   int stack[CALL_STACK_SIZE];
   struct call_stack *parent;
   int index;
   uint64_t call_count;
   uint64_t cycle_count;
} call_stack_t;


typedef struct {
   profiler_t profiler;
   int memory_size;
   int c816;
   int last_opcode;   
   int last_pc;
   void *root;
   call_stack_t *current;
   int profile_enabled;
   cpu_emulator_t *em;
#ifdef POPCHECK
   int pending_ret;
   int deferred_ret;
   int ret_addr[CALL_STACK_SIZE];
   uint64_t unmatched;
#endif
} profiler_call_t;


// One copy of these means profile_done is not thread safe, not concerned about this
static uint64_t total_cycles;
static double total_percent;

static int compare_nodes(const void *av, const void *bv) {
   const call_stack_t *a = (call_stack_t *) av;
   const call_stack_t *b = (call_stack_t *) bv;
   int ret = 0;
   for (int i = 0; i < a->index && i < b->index; i++) {
      if (a->stack[i] < b->stack[i]) {
         ret = -1;
         break;
      } else if (a->stack[i] > b->stack[i]) {
         ret = 1;
         break;
      }
   }
   if (ret == 0) {
      if (a->index < b->index) {
         ret = -1;
      } else if (a->index > b->index) {
         ret = 1;
      }
   }
   return ret;
}

static void p_init(void *ptr, cpu_emulator_t *em, int memory_size, int c816) {
   profiler_call_t *instance = (profiler_call_t *)ptr;

   instance->memory_size = memory_size;
   instance->c816 = c816;

   call_stack_t *root_context = (call_stack_t *)malloc(sizeof(call_stack_t));
   root_context->index = 0;
   root_context->cycle_count = 0;
   root_context->call_count = 0;
   root_context->parent = NULL;
   if (instance->root) {
      ttdestroy(instance->root, free);
   }
   instance->root = NULL;
   instance->current = *(call_stack_t **)ttsearch(root_context, &instance->root, compare_nodes);
   instance->profile_enabled = 1;
   instance->em = em;
#ifdef POPCHECK
   instance->pending_ret = 0;
   instance->deferred_ret = -1;
#endif
   my_em = em;
}

static void add_call(profiler_call_t *instance, int addr, int ret) {
   // TODO: What about interrupts
   if (instance->current->index < CALL_STACK_SIZE) {
#if DEBUG
      printf("*** pushing %04x to %d\n", addr, current->index);
#endif
      // Create a new child node, in case it's not already in the tree
      call_stack_t *child = (call_stack_t *) malloc(sizeof(call_stack_t));
      memcpy((void*) child, (void *)(instance->current), sizeof(call_stack_t));
      child->stack[child->index] = addr;
#ifdef POPCHECK
      instance->ret_addr[child->index] = ret;
#endif
      child->index++;
      child->parent = instance->current;
      child->cycle_count = 0;
      child->call_count = 0;
      instance->current = *(call_stack_t **)ttsearch(child, &instance->root, compare_nodes);
      // If the child already existed, then free the just created node
      if (instance->current != child) {
         free(child);
      }
      instance->current->call_count++;
   } else {
      printf("warning: call stack overflowed, disabling further profiling\n");
      for (int i = 0; i < instance->current->index; i++) {
         printf("warning: stack[%3d] = %04x\n", i, instance->current->stack[i]);
      }
      instance->profile_enabled = 0;
   }
}

#ifdef POPCHECK
static void pop_return(profiler_call_t *instance, int pc) {
   int d = instance->current->index;
   while (d > 0 && pc >= 0 && instance->ret_addr[d - 1] >= 0 && instance->ret_addr[d - 1] != pc) {
      d--;
   }
   if (d == 0) {
      // a jump, or an interrupt was taken straight after the return:
      // pop the top frame if its return address is reached later
      instance->unmatched++;
      if (instance->current->index > 0) {
         instance->deferred_ret = instance->ret_addr[instance->current->index - 1];
      }
      return;
   }
   while (instance->current->index >= d) {
      instance->current = instance->current->parent;
   }
}
#endif

static void p_profile_instruction(void *ptr, int pc, int opcode, int op1, int op2, int op3, int num_cycles) {
   profiler_call_t *instance = (profiler_call_t *)ptr;
   if (!instance->profile_enabled) {
      return;
   }
#ifdef POPCHECK
   if (instance->pending_ret) {
      instance->pending_ret = 0;
      pop_return(instance, pc);
   } else if (pc >= 0 && pc == instance->deferred_ret && instance->current->index > 0
              && instance->ret_addr[instance->current->index - 1] == pc) {
      instance->current = instance->current->parent;
   }
   if (pc == instance->deferred_ret) {
      instance->deferred_ret = -1;
   }
#endif
   instance->current->cycle_count += num_cycles;

   if (instance->c816 && instance->last_opcode == 0xFC) {
      //c816 JSR(abs,X)
      add_call(instance, pc, instance->last_pc >= 0 ? pc_add(instance->last_pc, 3) : -1);
   }

   //TODO: there may be merit in matching PER AAAA-1;BRx used in Communicator relocatable modules?
   if (opcode == 0x20) {
      int addr = ((pc & 0xFF0000) | (((op2 << 8) | op1) & 0xffff)) & (instance->memory_size - 1);
      add_call(instance, addr, pc >= 0 ? pc_add(pc, 3) : -1);
   } else if (instance->c816 && opcode == 0x22) {
      //c816 JSL
      int addr = ((op3 << 16) | (op2 << 8) | op1) & (instance->memory_size - 1);
      add_call(instance, addr, pc >= 0 ? pc_add(pc, 4) : -1);
   }else if ((opcode == 0x60) || (instance->c816 && opcode == 0x6B)) {
#ifdef POPCHECK
      instance->pending_ret = 1;
#else
      //TODO: should we check matching JSL/JSR?
      if (instance->current->parent) {
#if DEBUG
         printf("*** popping %d\n", current->index);
#endif
         instance->current = instance->current->parent;
      } else {
         printf("warning: call stack underflowed, re-initialize call graph\n");
         p_init(ptr, instance->em, instance->memory_size, instance->c816);
      }
#endif
   }
   instance->last_opcode = opcode;
   instance->last_pc = pc;
}

static void print_node(int c816, const call_stack_t *node) {
   int first = 1;
   double percent = 100.0 * (double) node->cycle_count / (double) total_cycles;
   total_percent += percent;
   printf("%8" PRIu64 " cycles (%10.6f%%) %8" PRIu64 " calls: ", node->cycle_count, percent, node->call_count);
   for (int i = 0; i < node->index; i++) {
      if (!first) {
         printf("->");
      }
      first = 0;
      char *name=symbol_lookup(node->stack[i]);
      if (name) {
         if (name[0] == '.') name++;
         printf("%s", name);
      } else {
         if (c816)
            printf("%06X", node->stack[i]);
         else
            printf("%04X", node->stack[i]);
      }
   }
   printf("\n");
}

static void count_call_walker(const void *nodep, const TVISIT which, const int depth) {
   if (which == tpostorder || which == tleaf) {
      total_cycles += (*(call_stack_t **)nodep)->cycle_count;
   }
}

static int _c816; //TODO: a bodge to avoid breaking in to musl_tsearch.h

static void dump_call_walker(const void *nodep, const TVISIT which, const int depth) {
   if (which == tpostorder || which == tleaf) {
      print_node(_c816, *(call_stack_t **)nodep);
   }
}

static void p_done(void *ptr) {
   profiler_call_t *instance = (profiler_call_t *)ptr;

   _c816 = instance->c816;

   total_cycles = 0;
   ttwalk(instance->root, count_call_walker);
   total_percent = 0;
   ttwalk(instance->root, dump_call_walker);
   printf("%8" PRIu64 " cycles (%10.6f%%)\n", total_cycles, total_percent);
#ifdef POPCHECK
   printf("%8" PRIu64 " returns not matching a call (treated as jumps)\n", instance->unmatched);
#endif
}

void *profiler_call_create(char *arg) {
   profiler_call_t *instance = (profiler_call_t *)calloc(1, sizeof(profiler_call_t));

   instance->profiler.name                = "call";
   instance->profiler.arg                 = arg ? strdup(arg) : "";
   instance->profiler.init                = p_init;
   instance->profiler.profile_instruction = p_profile_instruction;
   instance->profiler.done                = p_done;

   return instance;
}
