#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "profiler.h"

typedef struct {
   profiler_t profiler;
   int profile_min;
   int profile_max;
   int memory_size;
   int c816;
   address_t *profile_counts;
   int last_opcode;
   cpu_emulator_t *em;
} profiler_block_t;

static void p_init(void *ptr, cpu_emulator_t *em, int memory_size, int c816) {
   profiler_block_t *instance = (profiler_block_t *)ptr;

   // calloc zeroes the array here, hopefully avoiding page commits
   instance->profile_counts = (address_t *)calloc(memory_size + 1, sizeof(address_t));

   instance->memory_size = memory_size;
   instance->c816 = c816;

   if (instance->profile_max >= instance->memory_size)
      instance->profile_max = instance->memory_size - 1;
   if (instance->profile_min >= instance->memory_size)
      instance->profile_min = instance->memory_size - 1;

   instance->profile_counts[instance->memory_size].flags = 1;
   instance->em = em;
}

static void p_profile_instruction(void *ptr, int pc, int opcode, int op1, int op2, int op3, int num_cycles) {
   profiler_block_t *instance = (profiler_block_t *)ptr;
   int addr;
   if (pc >= instance->profile_min && pc <= instance->profile_max) {
      addr = pc & (instance -> memory_size - 1);
   } else {
      addr = instance->memory_size;
   }
   instance->profile_counts[addr].instructions++;
   instance->profile_counts[addr].cycles += num_cycles;
   // Test the test instruction to catch the destination of an indiect JMP
   // (this will break if the following instruction is interrupted)
   if (instance->last_opcode == 0x6c) {
      instance->profile_counts[addr].flags |= FLAG_JMP_IND;
   } else if (instance->last_opcode == 0x7c) {
      instance->profile_counts[addr].flags |= FLAG_JMP_INDX;
   } else if (instance->last_opcode == 0xdc && instance->c816) {
      //TODO: Ask Hoglet - separate flag for JML []?
      instance->profile_counts[addr].flags |= FLAG_JMP_INDX;
   } else if (instance->last_opcode == 0xfc && instance->c816) {
      //TODO: Ask Hoglet - separate flag for JSR (a,X)?
      instance->profile_counts[addr].flags |= FLAG_JMP_INDX;
   }
   if (opcode == 0x20) {
      // Note the destination of JSR <abs>
      if (!instance->c816 || pc >= 0) {
         addr = ((pc & 0xFF0000) | op2 << 8 | op1) & (instance->memory_size - 1);
         instance->profile_counts[addr].flags |= FLAG_JSR;
      }
   } else if (instance->c816 && opcode == 0x22) {
      // Note the destination of JSL <long>
      addr = (op3 << 16 | op2 << 8 | op1) & (instance->memory_size - 1);
      instance->profile_counts[addr].flags |= FLAG_JSR;
   } else if (opcode == 0x4c) {
      // Note the destination of JMP <abs>
      if (!instance->c816 || pc >= 0) {
         addr = ((pc & 0xFF0000) | op2 << 8 | op1) & (instance->memory_size - 1);
         instance->profile_counts[addr].flags |= FLAG_JMP;
      }
   } else if (instance->c816 && opcode == 0x5c) {
      // Note the destination of JML <long>
      addr = (op1 + (op2 << 8) + (op3 << 16)) & (instance->memory_size - 1);
      instance->profile_counts[addr].flags |= FLAG_JMP;
   } else if (pc >= 0 && (((opcode & 0x1f) == 0x10) || (opcode == 0x80))) {
      // Note the destination of Bxx <rel>
      int offs = 2 + ((int8_t)(op1)); // calculate offs separately for BB/FB as it might wrap
      addr = pc_add(pc, offs) & (instance->memory_size - 1);
      instance->profile_counts[addr  ].flags |= offs < 0 ? FLAG_BB_TAKEN : FLAG_FB_TAKEN;
      instance->profile_counts[pc_add(pc, 2)].flags |= offs < 0 ? FLAG_BB_NOT_TAKEN : FLAG_FB_NOT_TAKEN;
   } else if (pc >=0 && instance->c816 && opcode == 0x82) {
      //BRL
      int offs = 3 + (int16_t)(op1 + (op2 << 8)); // calculate offs separately for BB/FB as it might wrap
      addr = pc_add(pc, offs) & (instance->memory_size - 1);
      instance->profile_counts[addr  ].flags |= offs < 0 ? FLAG_BB_TAKEN : FLAG_FB_TAKEN;
      instance->profile_counts[pc_add(pc, 3)].flags |= offs < 0 ? FLAG_BB_NOT_TAKEN : FLAG_FB_NOT_TAKEN;
   }
   instance->last_opcode = opcode;
}

static void p_done(void *ptr) {
   profiler_block_t *instance = (profiler_block_t *)ptr;
   address_t *block_counts = calloc(instance->memory_size + 1, sizeof(address_t));

   int current_block = instance->memory_size;
   int addr;
   for (addr = 0; addr <= instance->memory_size; addr++) {
      if (instance->profile_counts[addr].flags) {
         current_block = addr;
         block_counts[current_block].flags = instance->profile_counts[addr].flags;
         block_counts[current_block].calls = instance->profile_counts[addr].instructions;
      }
      block_counts[current_block].cycles += instance->profile_counts[addr].cycles;
      block_counts[current_block].instructions += instance->profile_counts[addr].instructions;
   }
   profiler_output_helper(block_counts, 0, 1, instance->em, instance->memory_size);
}

void *profiler_block_create(char *arg) {

   profiler_block_t *instance = (profiler_block_t *)calloc(1, sizeof(profiler_block_t));

   instance->profiler.name                = "block";
   instance->profiler.arg                 = arg ? strdup(arg) : "";
   instance->profiler.init                = p_init;
   instance->profiler.profile_instruction = p_profile_instruction;
   instance->profiler.done                = p_done;
   instance->profile_min                  = 0x0000;
   instance->profile_max                  = INT_MAX;

   if (arg && strlen(arg) > 0) {
      char *min    = strtok(arg, ",");
      char *max    = strtok(NULL, ",");
      if (min && strlen(min) > 0) {
         instance->profile_min = strtol(min, (char **)NULL, 16);
      }
      if (max && strlen(max) > 0) {
         instance->profile_max = strtol(max, (char **)NULL, 16);
      }
   }

   return instance;
}
