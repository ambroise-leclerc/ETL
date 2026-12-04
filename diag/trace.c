/* Temporary diagnostic: where does a program that prints nothing spend its time? */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sim_avr.h>
#include <sim_elf.h>

#define MAXPC 0x8000
static char* names[MAXPC];
static unsigned long hits[MAXPC];

int main(int argc, char** argv) {
    static elf_firmware_t f;
    FILE* syms = fopen(argv[2], "r");
    char line[2048], type, name[1900];
    unsigned long address;
    while (fgets(line, sizeof line, syms))
        if (sscanf(line, "%lx %c %1899[^\n]", &address, &type, name) == 3 && address < MAXPC && strchr("tTwW", type))
            names[address] = strdup(name);
    if (elf_read_firmware(argv[1], &f)) return 1;
    avr_t* avr = avr_make_mcu_by_name("atmega328p");
    avr_init(avr);
    f.frequency = 16000000;
    avr_load_firmware(avr, &f);

    FILE* image = fopen(argv[3], "rb");
    static unsigned char expected[0x10000];
    size_t size = fread(expected, 1, sizeof expected, image), differences = 0, first = 0;
    for (size_t i = 0; i < size && i <= avr->flashend; ++i)
        if (avr->flash[i] != expected[i] && !differences++) first = i;
    printf("image %zu bytes, flash %u, flashsize loaded %u at 0x%x, differences %zu, first at 0x%zx\n", size,
           avr->flashend + 1, f.flashsize, f.flashbase, differences, first);

    int printed = 0, resets = 0, state = cpu_Running;
    unsigned minsp = 0xffff;
    unsigned long long steps = 0;
    for (; steps < 20000000ULL && state != cpu_Done && state != cpu_Crashed; ++steps) {
        unsigned pc = avr->pc;
        unsigned sp = avr->data[0x5d] | (avr->data[0x5e] << 8);
        if (sp && sp < minsp) minsp = sp;
        if (pc == 0 && steps && resets++ < 5) printf("back at 0 after %llu steps, sp 0x%x\n", steps, sp);
        if (pc < MAXPC) {
            if (names[pc] && !hits[pc] && printed++ < 400)
                printf("step %llu pc 0x%04x sp 0x%04x %s\n", steps, pc, sp, names[pc]);
            hits[pc]++;
        }
        static unsigned ring[64];
        ring[steps % 64] = pc;
        state = avr_run(avr);
        if (state == cpu_Crashed || state == cpu_Done) {
            for (int back = 63; back >= 0 && state == cpu_Crashed; --back) {
                unsigned p = ring[(steps - back) % 64], s = p < MAXPC ? p : 0;
                while (s && !names[s]) --s;
                printf("last 0x%04x %s+0x%x\n", p, names[s] ? names[s] : "?", p - s);
            }
        }
    }
    printf("stopped: steps %llu state %d pc 0x%x resets %d min sp 0x%x\n", steps, state, avr->pc, resets, minsp);
    for (int n = 0; n < 40; ++n) {
        unsigned best = 0;
        for (unsigned i = 1; i < MAXPC; ++i)
            if (hits[i] > hits[best]) best = i;
        if (!hits[best]) break;
        unsigned s = best;
        while (s && !names[s]) --s;
        printf("hot 0x%04x %lu %s+0x%x\n", best, hits[best], names[s] ? names[s] : "?", best - s);
        hits[best] = 0;
    }
    return 0;
}
