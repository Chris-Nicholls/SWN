#include <stdio.h>
#include "drum_voice.h"
int main(void){
    for (uint8_t i=0;i<kNumDrumVoices;i++){
        const DrumVoiceEntry *e=&kDrumVoiceRegistry[i];
        if (e->category!=DRUM_CAT_OTHER) continue;
        printf("  %-22s %5zu B  %s\n", e->name, e->ops->state_size,
               e->ops->state_size<=768?"selectable":"SKIPPED (over 768)");
    }
    return 0;
}
