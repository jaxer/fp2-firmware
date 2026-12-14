// Byte-at-a-time reader retained to check the staged segment reader.
bool flight_read_reference(void *context, uint32_t offset, void *output, size_t count) {
    (void)context;
    if (offset>fp2_mss_flight_bytes() || count>fp2_mss_flight_bytes()-offset) return false;
    uint8_t *to=output;
    for (size_t i=0;i<count;++i) {
        uint32_t at=offset+(uint32_t)i;
        if (at<sizeof(flight.header)) to[i]=((const uint8_t *)&flight.header)[at];
        else if ((at-=sizeof(flight.header))<flight.header.state_bytes) to[i]=flight.shadow[at];
        else if ((at-=flight.header.state_bytes)<flight.used) to[i]=flight.ring[(flight.head+at)%FP2_FLIGHT_RING];
        else if ((at-=flight.used)<flight.header.model_bytes) to[i]=((const uint8_t *)flight.replay.config->person_model)[at];
        else to[i]=0;
    }
    return true;
}

// Exercise maximum checkpoint/model size and an unaligned, wrapping ring.
unsigned flight_maximum_stage_fixture(void) {
    static Fp2RadarPersonModel model;
    static Fp2RadarFrameConfig config;
    config.person_model=&model;
    flight.replay.config=&config;
    flight.header.state_bytes=sizeof(flight.shadow);
    flight.header.model_bytes=sizeof(model);
    flight.used=sizeof(flight.ring);
    flight.head=1;
    flight.header.bytes=sizeof(flight.header)+flight.header.state_bytes+flight.used+sizeof(model);
    return fp2_mss_flight_bytes();
}
