#pragma once

static OrbisPthread kbm_thread;
static int kbm_stop=0,kbm_done=0;

// Notificacoes periodicas de diagnostico.
static const bool kDiag=true;

// true = consulta o teclado por GET_REPORT.
// false = leitura por interrupcao.
static const bool kKbPollOnly=false;

// Tenta desanexar o driver do sistema.
static const bool kTryDetach=true;

static const int kMousePollMs=4;
static const int kKeyboardPollMs=20;

// --- Estado compartilhado do mouse ---
static int mouse_lock=0,mouse_online=0;
static MouseWindow shared_motion={};

static inline void mouse_enter() {
    while(__atomic_exchange_n(&mouse_lock,1,__ATOMIC_ACQUIRE))
        sceKernelUsleep(50);
}

static inline void mouse_leave() {
    __atomic_store_n(&mouse_lock,0,__ATOMIC_RELEASE);
}

static void mouse_reset(bool online) {
    mouse_enter();
    shared_motion={};
    mouse_leave();
    __atomic_store_n(&mouse_online,online?1:0,__ATOMIC_RELEASE);
}

// --- Estado compartilhado do teclado ---
static int kb_lock=0,kb_online=0;
static BootKeyboard shared_keys={};

static inline void kb_enter() {
    while(__atomic_exchange_n(&kb_lock,1,__ATOMIC_ACQUIRE))
        sceKernelUsleep(50);
}

static inline void kb_leave() {
    __atomic_store_n(&kb_lock,0,__ATOMIC_RELEASE);
}

static void kb_reset(bool online) {
    kb_enter();
    shared_keys={};
    kb_leave();
    __atomic_store_n(&kb_online,online?1:0,__ATOMIC_RELEASE);
}

static void debug_kbd(const char *src,const uint8_t *p,int n) {
    Text t={};
    t.add("ProCon KBD ");
    t.add(src);
    t.add(" n=");
    t.number((uint32_t)(n<0?0:n));
    t.add("\nraw:");

    for(int i=0;i<n && i<10;++i) {
        t.add(" ");
        t.number(p[i]);
    }

    diag(t.data);
}

// --- Diagnostico do mouse ---
static void debug_packet(
    bool valid,
    unsigned buttons,
    const uint8_t *p,
    int n,
    bool polled
) {
    Text t={};

    t.add("ProCon MOUSE ");
    t.add(polled?"GET ":"INT ");

    if(valid) {
        t.add("btn=");
        t.number(buttons);
    } else {
        t.add("BAD");
    }

    t.add(" n=");
    t.number((uint32_t)(n<0?0:n));
    t.add("\nraw:");

    for(int i=0;i<n && i<10;++i) {
        t.add(" ");
        t.number(p[i]);
    }

    diag(t.data);
}

static void debug_open(
    unsigned in_size,
    unsigned rep,
    bool described,
    int want
) {
    Text t={};

    t.add("ProCon MOUSE open\nin_size=");
    t.number(in_size);
    t.add(" rep=");
    t.number(rep);
    t.add(" desc=");
    t.number(described?1u:0u);
    t.add(" want=");
    t.number((uint32_t)want);

    diag(t.data);
}

// --- Dispositivo HID ---
struct BootDevice {
    Device device;
    uint8_t protocol;
    bool claimed,switched,described;
    bool generic_keyboard;
    HidLayout mouse_layout;
    KbdLayout keyboard_layout;
};

// Corrige relatorio GET_REPORT que retorna o corpo sem o ID.
static int fix_report(
    uint8_t *p,
    int got,
    int want,
    const HidLayout &l
) {
    if(l.ids && got>0 && got==want-1 && want<=64) {
        for(int i=got;i>0;--i)
            p[i]=p[i-1];

        p[0]=(uint8_t)l.id;
        return want;
    }

    return got;
}

// ============================================================
// THREAD DE CONSULTA DOS BOTOES DO MOUSE
// ============================================================

static volatile int poll_run=0;
static OrbisPthread poll_thread;
static BootDevice poll_dev={};

static int poll_rep=9;

static uint32_t poll_ok=0,poll_bad=0;
static uint64_t poll_last_ok=0,poll_max_call=0;
static int poll_cur_btn=-1;

static void *mouse_button_poller(void*) {
    unsigned fails=0,logged=0;
    int last_btn=-1;

    while(__atomic_load_n(&poll_run,__ATOMIC_ACQUIRE)) {
        uint8_t p[64]={};

        uint64_t t0=sceKernelGetProcessTime();

        int got=p_sceUsbdControlTransfer(
            poll_dev.device.handle,
            0xa1,
            1,
            0x0100|(
                poll_dev.mouse_layout.ids
                ?(int)poll_dev.mouse_layout.id
                :0
            ),
            poll_dev.device.iface,
            p,
            poll_rep,
            20
        );

        uint64_t t1=sceKernelGetProcessTime();

        if(t1-t0>__atomic_load_n(&poll_max_call,__ATOMIC_RELAXED)) {
            __atomic_store_n(
                &poll_max_call,
                t1-t0,
                __ATOMIC_RELAXED
            );
        }

        if(got>0) {
            __atomic_add_fetch(&poll_ok,1,__ATOMIC_RELAXED);
            __atomic_store_n(&poll_last_ok,t1,__ATOMIC_RELAXED);
        } else {
            __atomic_add_fetch(&poll_bad,1,__ATOMIC_RELAXED);
        }

        if(got>0) {
            got=fix_report(
                p,
                got,
                poll_rep,
                poll_dev.mouse_layout
            );

            fails=0;

            BootMouse input={};

            bool ok=decode_mouse_compatible(
                poll_dev.mouse_layout,
                poll_dev.described,
                p,
                (size_t)got,
                input
            );

            if(ok) {
                __atomic_store_n(
                    &poll_cur_btn,
                    (int)input.buttons,
                    __ATOMIC_RELAXED
                );
            }

            if(ok && (int)input.buttons!=last_btn) {
                last_btn=(int)input.buttons;

                mouse_enter();
                shared_motion.buttons=input.buttons;
                mouse_leave();

                if(kDiag && logged<20) {
                    ++logged;
                    debug_packet(true,input.buttons,p,got,true);
                }
            } else if(!ok && kDiag && logged<20) {
                ++logged;
                debug_packet(false,0,p,got,true);
            }

        } else if(++fails==5 && kDiag) {
            Text t={};
            t.add("ProCon MOUSE poll fails\nerr=");
            t.hex((uint32_t)got);
            diag(t.data);
        }

        sceKernelUsleep(8000);
    }

    return 0;
}

static void poll_stop() {
    __atomic_store_n(&poll_run,0,__ATOMIC_RELEASE);
    sceKernelUsleep(30000);
}

// ============================================================
// THREAD DE CONSULTA DO TECLADO BOOT
// ============================================================

static volatile int kb_poll_run=0;
static OrbisPthread kb_poll_thread;
static BootDevice kb_dev={};

static uint32_t kb_poll_ok=0;
static uint32_t kb_poll_bad=0;
static uint32_t kb_poll_changes=0;

static void *keyboard_poller(void*) {
    unsigned fails=0,logged=0;
    uint8_t last[8]={};

    while(__atomic_load_n(&kb_poll_run,__ATOMIC_ACQUIRE)) {
        uint8_t p[64]={};

        int got=p_sceUsbdControlTransfer(
            kb_dev.device.handle,
            0xa1,
            1,
            0x0100,
            kb_dev.device.iface,
            p,
            8,
            20
        );

        if(got==8) {
            __atomic_add_fetch(&kb_poll_ok,1,__ATOMIC_RELAXED);

            fails=0;

            bool changed=false;

            for(int i=0;i<8;++i) {
                if(p[i]!=last[i])
                    changed=true;
            }

            if(changed) {
                for(int i=0;i<8;++i)
                    last[i]=p[i];

                __atomic_add_fetch(
                    &kb_poll_changes,
                    1,
                    __ATOMIC_RELAXED
                );

                BootKeyboard k={};

                if(decode_keyboard(p,8,k)) {
                    kb_enter();
                    shared_keys=k;
                    kb_leave();
                }

                if(kDiag && logged<20) {
                    ++logged;
                    debug_kbd("GET",p,8);
                }
            }

        } else {
            __atomic_add_fetch(&kb_poll_bad,1,__ATOMIC_RELAXED);

            if(++fails==5 && kDiag) {
                Text t={};
                t.add("ProCon KBD poll fails\nerr=");
                t.hex((uint32_t)got);
                diag(t.data);
            }
        }

        sceKernelUsleep(8000);
    }

    return 0;
}

static void kb_poll_stop() {
    if(!__atomic_load_n(&kb_poll_run,__ATOMIC_ACQUIRE))
        return;

    __atomic_store_n(&kb_poll_run,0,__ATOMIC_RELEASE);
    sceKernelUsleep(60000);
}

// ============================================================
// FECHAMENTO DO DISPOSITIVO
// ============================================================

static void close_boot(BootDevice &b,unsigned which) {
    if(which)
        poll_stop();
    else
        kb_poll_stop();

    if(b.device.handle) {

        if(b.switched && !b.generic_keyboard) {
            p_sceUsbdControlTransfer(
                b.device.handle,
                0x21,
                0x0b,
                b.protocol,
                b.device.iface,
                0,
                0,
                500
            );
        }

        if(b.claimed) {
            p_sceUsbdReleaseInterface(
                b.device.handle,
                b.device.iface
            );
        }

        p_sceUsbdClose(b.device.handle);
    }

    b={};
}

// ============================================================
// DETECCAO DO DRIVER DO SISTEMA
// ============================================================

static void kdrv_probe(BootDevice &b,unsigned which) {
    static unsigned done=0;

    if(done&(1u<<which))
        return;

    done|=1u<<which;

    int active=-999;
    int det=-999;

    if(p_kdrv_active) {
        active=p_kdrv_active(
            b.device.handle,
            b.device.iface
        );
    }

    if(kTryDetach && p_kdrv_detach && active>0) {
        det=p_kdrv_detach(
            b.device.handle,
            b.device.iface
        );
    }

    if(kDiag) {
        Text t={};

        t.add("ProCon ");
        t.add(which?"MOUSE":"KBD");
        t.add(" kdrv\nfn=");

        t.number(
            (p_kdrv_active?1u:0u)+
            (p_kdrv_detach?2u:0u)
        );

        t.add(" active=");
        t.hex((uint32_t)active);

        t.add(" detach=");
        t.hex((uint32_t)det);

        diag(t.data);
    }
}

// ============================================================
// ABERTURA DO DISPOSITIVO
// ============================================================

static bool open_boot(BootDevice &b,Driver kind) {
    BootStats &stats=boot_stats[
        kind==BOOT_MOUSE?1:0
    ];

    if(!find_device(b.device,kind))
        return false;

    kdrv_probe(
        b,
        kind==BOOT_MOUSE?1u:0u
    );

    int r=p_sceUsbdClaimInterface(
        b.device.handle,
        b.device.iface
    );

    if(r) {
        stats.stage=2;
        stats.error=r;

        error("Claim keyboard/mouse interface",r);

        close_boot(
            b,
            kind==BOOT_MOUSE?1u:0u
        );

        return false;
    }

    b.claimed=true;

    // Teclado HID generico: le e interpreta o descritor HID.
    if(
        kind==BOOT_KEYBOARD &&
        b.device.driver==GENERIC_HID
    ) {
        uint8_t desc[1024]={};

        int len=p_sceUsbdControlTransfer(
            b.device.handle,
            0x81,
            6,
            0x2200,
            b.device.iface,
            desc,
            sizeof(desc),
            500
        );

        if(
            len<=0 ||
            len>1024 ||
            !parse_keyboard_hid(
                desc,
                (size_t)len,
                b.keyboard_layout
            )
        ) {
            stats.stage=3;
            stats.error=len;

            close_boot(b,0);

            return false;
        }

        b.generic_keyboard=true;
        b.protocol=1;
        b.switched=false;

        stats.stage=5;
        stats.error=0;

        p_sceUsbdControlTransfer(
            b.device.handle,
            0x21,
            0x0a,
            4<<8,
            b.device.iface,
            0,
            0,
            100
        );

        return true;
    }

    r=p_sceUsbdControlTransfer(
        b.device.handle,
        0x21,
        0x0b,
        (kind==BOOT_MOUSE && b.described)?1:0,
        b.device.iface,
        0,
        0,
        500
    );

    if(r) {
        stats.stage=4;
        stats.error=r;

        error("Select HID boot protocol",r);

        close_boot(
            b,
            kind==BOOT_MOUSE?1u:0u
        );

        return false;
    }

    b.switched=true;

    p_sceUsbdControlTransfer(
        b.device.handle,
        0x21,
        0x0a,
        4<<8,
        b.device.iface,
        0,
        0,
        100
    );

    stats.stage=5;
    stats.error=0;

    return true;
}

// ============================================================
// THREADS DE LEITURA
// ============================================================

static int reader_done[3]={};
static OrbisPthread reader_threads[3];

static bool stop_input() {
    return
        __atomic_load_n(&kbm_stop,__ATOMIC_ACQUIRE) ||
        __atomic_load_n(&disabled,__ATOMIC_ACQUIRE);
}

static void reset_output(unsigned index,Snapshot &output) {
    (void)output;

    if(index)
        mouse_reset(false);
    else
        kb_reset(false);
}

static void *boot_reader(void *argument) {
    unsigned index=(unsigned)(uintptr_t)argument;

    Driver kind=index?BOOT_MOUSE:BOOT_KEYBOARD;

    BootDevice device={};
    BootKeyboard keys={};
    MouseWindow motion={};

    BootStats &stats=boot_stats[index];

    Snapshot &output=index?mouse_input:keyboard_input;

    uint64_t retry=0;
    uint64_t last_valid=0;
    uint64_t last_control=0;
    uint64_t last_loop=0;
    uint64_t max_gap=0;
    uint64_t last_poll=0;

    unsigned poll_fail=0;

    uint64_t next_status=
        sceKernelGetProcessTime()+
        (index?25000000:15000000);

    unsigned summaries=0;
    unsigned dbg=0;
    unsigned rep=0;
    unsigned kdbg=0;
    unsigned kpoll_fail=0;

    bool kb_poll_mode=kKbPollOnly;

    uint8_t last_buttons=0xff;
    uint8_t last_raw[8]={};

    int want=0;

    while(!stop_input()) {
        uint64_t now=sceKernelGetProcessTime();

        // Tenta abrir o dispositivo.
        if(!device.device.handle && now>=retry) {
            keys={};
            motion={};

            reset_output(index,output);

            bool opened=open_boot(device,kind);

            if(opened && !index) {
                kb_dev=device;

                kb_poll_mode=
                    kKbPollOnly &&
                    !device.generic_keyboard;

                kpoll_fail=0;

                __atomic_store_n(
                    &kb_online,
                    1,
                    __ATOMIC_RELEASE
                );

                // GET_REPORT fica restrito ao teclado boot.
                if(!device.generic_keyboard && !kKbPollOnly) {
                    __atomic_store_n(
                        &kb_poll_run,
                        1,
                        __ATOMIC_RELEASE
                    );

                    scePthreadCreate(
                        &kb_poll_thread,
                        0,
                        keyboard_poller,
                        0,
                        "procon-kbd-poll"
                    );
                }

                if(kDiag) {
                    Text t={};

                    t.add("ProCon KBD open\nin_size=");
                    t.number((unsigned)device.device.in_size);

                    diag(t.data);
                }
            }

            if(opened && index) {
                __atomic_store_n(
                    &mouse_online,
                    1,
                    __ATOMIC_RELEASE
                );

                poll_fail=0;

                rep=device.described
                    ?(device.mouse_layout.ids?1u:0u)+
                     ((unsigned)device.mouse_layout.bits+7u)/8u
                    :0u;

                want=(int)device.device.in_size;

                if(rep>0 && (int)rep<want)
                    want=(int)rep;

                poll_dev=device;
                poll_rep=(int)(rep>0?rep:9);

                __atomic_store_n(
                    &poll_run,
                    1,
                    __ATOMIC_RELEASE
                );

                scePthreadCreate(
                    &poll_thread,
                    0,
                    mouse_button_poller,
                    0,
                    "procon-mouse-poll"
                );

                if(kDiag) {
                    debug_open(
                        (unsigned)device.device.in_size,
                        rep,
                        device.described,
                        want
                    );
                }
            }

            retry=sceKernelGetProcessTime()+2000000;

            last_valid=now;
            last_control=now;
        }

        bool kb_polling=(!index && kb_poll_mode);

        // Modo GET_REPORT: somente teclado boot.
        if(device.device.handle && kb_polling) {
            uint8_t packet[64]={};

            int got=p_sceUsbdControlTransfer(
                device.device.handle,
                0xa1,
                1,
                0x0100,
                device.device.iface,
                packet,
                8,
                20
            );

            now=sceKernelGetProcessTime();

            if(got==8) {
                kpoll_fail=0;

                if(decode_keyboard(packet,8,keys)) {
                    kb_enter();
                    shared_keys=keys;
                    kb_leave();

                    ++stats.valid;
                    ++stats.control;

                    last_valid=now;

                    Mapped input=map_keyboard(keys);

                    if(
                        input.buttons ||
                        input.lx!=128 ||
                        input.ly!=128
                    ) {
                        ++stats.actions;
                    }

                    if(kDiag && kdbg<20) {
                        bool diff=false;

                        for(int i=0;i<8;++i) {
                            if(packet[i]!=last_raw[i])
                                diff=true;
                        }

                        if(diff) {
                            ++kdbg;

                            for(int i=0;i<8;++i)
                                last_raw[i]=packet[i];

                            debug_kbd("GET",packet,8);
                        }
                    }

                } else {
                    ++stats.invalid;

                    keys={};

                    kb_enter();
                    shared_keys={};
                    kb_leave();
                }

            } else {
                ++kpoll_fail;

                if(kpoll_fail==5 && kDiag) {
                    Text t={};

                    t.add("ProCon KBD getrep fails\nerr=");
                    t.hex((uint32_t)got);

                    diag(t.data);
                }

                if(kpoll_fail>=25) {
                    kb_poll_mode=false;

                    if(kDiag) {
                        Text t={};
                        t.add("ProCon KBD: back to interrupt mode");
                        diag(t.data);
                    }
                }
            }

            sceKernelUsleep(7000);
        }

        // Leitura por interrupcao.
        if(device.device.handle && !kb_polling) {
            uint8_t packet[64]={};

            int n=0;
            bool polled=false;

            int read_size=index
                ?(want>0?want:(int)device.device.in_size)
                :(device.device.in_size>0
                    ?(int)device.device.in_size
                    :8);

            if(read_size>64)
                read_size=64;

            int result=p_sceUsbdInterruptTransfer(
                device.device.handle,
                device.device.in,
                packet,
                read_size,
                &n,
                index?kMousePollMs:kKeyboardPollMs
            );

            now=sceKernelGetProcessTime();

            if(usb_timeout(result) && n==0) {
                ++stats.timeouts;

                // Fallback GET_REPORT somente para teclado boot.
                if(
                    !index &&
                    !device.generic_keyboard &&
                    now-last_valid>=500000 &&
                    now-last_control>=500000
                ) {
                    last_control=now;

                    int got=p_sceUsbdControlTransfer(
                        device.device.handle,
                        0xa1,
                        1,
                        0x0100,
                        device.device.iface,
                        packet,
                        8,
                        20
                    );

                    if(got==8) {
                        n=got;
                        result=0;
                        ++stats.control;
                    }
                }

                // Mouse: consulta o estado atual enquanto parado.
                if(
                    index &&
                    rep>0 &&
                    poll_fail<5 &&
                    now-last_poll>=8000
                ) {
                    last_poll=now;

                    int got=p_sceUsbdControlTransfer(
                        device.device.handle,
                        0xa1,
                        1,
                        0x0100|(
                            device.mouse_layout.ids
                            ?(int)device.mouse_layout.id
                            :0
                        ),
                        device.device.iface,
                        packet,
                        (int)rep,
                        20
                    );

                    if(got>0) {
                        got=fix_report(
                            packet,
                            got,
                            (int)rep,
                            device.mouse_layout
                        );

                        n=got;
                        result=0;
                        polled=true;

                        ++stats.control;
                        poll_fail=0;

                    } else if(++poll_fail==5 && kDiag) {
                        Text t={};

                        t.add("ProCon MOUSE GET_REPORT fails\nerr=");
                        t.hex((uint32_t)got);

                        diag(t.data);
                    }
                }
            }

            if(!result || (usb_timeout(result) && n>0)) {
                bool valid=false;

                if(n>=0 && n<=64) {
                    if(index) {
                        size_t step=
                            (rep>0 && (size_t)n>rep)
                            ?(size_t)rep
                            :(size_t)n;

                        if(step>0) {
                            for(
                                size_t off=0;
                                off<(size_t)n;
                                off+=step
                            ) {
                                size_t len=
                                    (off+step<=(size_t)n)
                                    ?step
                                    :(size_t)n-off;

                                BootMouse input={};

                                bool one=decode_mouse_compatible(
                                    device.mouse_layout,
                                    device.described,
                                    packet+off,
                                    len,
                                    input
                                );

                                if(one && polled) {
                                    input.x=0;
                                    input.y=0;
                                }

                                if(one) {
                                    mouse_enter();
                                    add_mouse(shared_motion,input);
                                    mouse_leave();

                                    valid=true;

                                    if(
                                        input.buttons ||
                                        input.x ||
                                        input.y
                                    ) {
                                        ++stats.actions;
                                    }
                                }

                                if(
                                    kDiag &&
                                    dbg<40 &&
                                    (!one || input.buttons!=last_buttons)
                                ) {
                                    ++dbg;

                                    if(one)
                                        last_buttons=input.buttons;

                                    debug_packet(
                                        one,
                                        input.buttons,
                                        packet+off,
                                        (int)len,
                                        polled
                                    );
                                }
                            }
                        }

                    } else {
                        // Teclado boot ou HID generico.
                        valid=device.generic_keyboard
                            ?decode_keyboard_report(
                                device.keyboard_layout,
                                packet,
                                (size_t)n,
                                keys
                            )
                            :decode_keyboard(
                                packet,
                                (size_t)n,
                                keys
                            );

                        if(valid) {
                            kb_enter();
                            shared_keys=keys;
                            kb_leave();

                            Mapped input=map_keyboard(keys);

                            if(
                                input.buttons ||
                                input.lx!=128 ||
                                input.ly!=128
                            ) {
                                ++stats.actions;
                            }

                            if(kDiag && kdbg<20) {
                                bool diff=false;

                                for(int i=0;i<8 && i<n;++i) {
                                    if(packet[i]!=last_raw[i])
                                        diff=true;
                                }

                                if(diff) {
                                    ++kdbg;

                                    for(int i=0;i<8;++i) {
                                        last_raw[i]=
                                            (i<n)?packet[i]:0;
                                    }

                                    debug_kbd("INT",packet,n);
                                }
                            }
                        }
                    }
                }

                if(valid) {
                    ++stats.valid;
                    last_valid=now;
                    notify_status(true);

                } else {
                    ++stats.invalid;

                    if(!index) {
                        keys={};
                        motion={};

                        kb_enter();
                        shared_keys={};
                        kb_leave();
                    }
                }

            } else if(!usb_timeout(result)) {
                stats.stage=6;
                stats.error=result;

                error(
                    index?"Mouse read":"Keyboard read",
                    result
                );

                keys={};
                motion={};

                reset_output(index,output);
                close_boot(device,index);
            }
        }

        now=sceKernelGetProcessTime();

        if(device.device.handle) {
            if(index) {
                __atomic_store_n(
                    &mouse_online,
                    1,
                    __ATOMIC_RELEASE
                );
            } else {
                __atomic_store_n(
                    &kb_online,
                    1,
                    __ATOMIC_RELEASE
                );
            }

            if(last_loop && now-last_loop>max_gap)
                max_gap=now-last_loop;

            last_loop=now;

        } else {
            last_loop=0;
            reset_output(index,output);
        }

        if(kDiag && summaries<4 && now>=next_status) {
            Text t={};

            t.add("ProCon 0.3 ");
            t.add(index?"MOUSE":"KEYBOARD");

            t.add("\npackets=");
            t.number(stats.valid);

            t.add(" active=");
            t.number(stats.actions);

            t.add("\ngap_ms=");
            t.number((uint32_t)(max_gap/1000));

            t.add(" bad=");
            t.number(stats.invalid);

            t.add("\nerror=");
            t.hex((uint32_t)stats.error);

            t.add(" stage=");
            t.number((uint32_t)stats.stage);

            t.add(" cand=");
            t.number(stats.candidates);

            t.add(" timeouts=");
            t.number(stats.timeouts);

            diag(t.data);

            ++summaries;
            next_status=now+20000000;
        }

        sceKernelUsleep(
            device.device.handle?1000:10000
        );
    }

    reset_output(index,output);
    close_boot(device,index);

    __atomic_store_n(
        &reader_done[index],
        1,
        __ATOMIC_RELEASE
    );

    return 0;
}

// ============================================================
// PUBLICACAO DO ESTADO DO MOUSE E TECLADO
// ============================================================

static void *mouse_ticker(void*) {
    uint64_t next_hb=
        sceKernelGetProcessTime()+8000000;

    uint64_t next_kb=
        sceKernelGetProcessTime()+10000000;

    unsigned hb=0;
    unsigned kbh=0;

    while(!stop_input()) {
        uint64_t now=sceKernelGetProcessTime();

        if(
            kDiag &&
            hb<4 &&
            now>=next_hb &&
            __atomic_load_n(&poll_run,__ATOMIC_ACQUIRE)
        ) {
            uint64_t lo=__atomic_load_n(
                &poll_last_ok,
                __ATOMIC_RELAXED
            );

            int cb=__atomic_load_n(
                &poll_cur_btn,
                __ATOMIC_RELAXED
            );

            Text t={};

            t.add("ProCon MOUSE poll\nok=");
            t.number(
                __atomic_load_n(&poll_ok,__ATOMIC_RELAXED)
            );

            t.add(" fail=");
            t.number(
                __atomic_load_n(&poll_bad,__ATOMIC_RELAXED)
            );

            t.add("\nage_ms=");
            t.number(
                (uint32_t)(lo?(now-lo)/1000:99999)
            );

            t.add(" max_ms=");
            t.number(
                (uint32_t)(
                    __atomic_load_n(
                        &poll_max_call,
                        __ATOMIC_RELAXED
                    )/1000
                )
            );

            t.add("\nbtn=");
            t.number((uint32_t)(cb<0?255:cb));

            diag(t.data);

            ++hb;
            next_hb=now+6000000;
        }

        if(
            kDiag &&
            kbh<3 &&
            now>=next_kb &&
            __atomic_load_n(&kb_poll_run,__ATOMIC_ACQUIRE)
        ) {
            Text t={};

            t.add("ProCon KBD poll\nok=");
            t.number(
                __atomic_load_n(&kb_poll_ok,__ATOMIC_RELAXED)
            );

            t.add(" fail=");
            t.number(
                __atomic_load_n(&kb_poll_bad,__ATOMIC_RELAXED)
            );

            t.add(" chg=");
            t.number(
                __atomic_load_n(
                    &kb_poll_changes,
                    __ATOMIC_RELAXED
                )
            );

            diag(t.data);

            ++kbh;
            next_kb=now+7000000;
        }

        if(__atomic_load_n(&kb_online,__ATOMIC_ACQUIRE)) {
            kb_enter();

            Mapped km=map_keyboard(shared_keys);

            kb_leave();

            publish(keyboard_input,km,now);

        } else {
            publish(keyboard_input,neutral_pad(),0);
        }

        if(__atomic_load_n(&mouse_online,__ATOMIC_ACQUIRE)) {
            mouse_enter();

            Mapped m=sample_mouse(shared_motion,now);

            mouse_leave();

            publish(mouse_input,m,now);

        } else {
            publish(mouse_input,neutral_pad(),0);
        }

        sceKernelUsleep(2000);
    }

    publish(mouse_input,neutral_pad(),0);
    publish(keyboard_input,neutral_pad(),0);

    __atomic_store_n(
        &reader_done[2],
        1,
        __ATOMIC_RELEASE
    );

    return 0;
}

// ============================================================
// WORKER PRINCIPAL
// ============================================================

static void *keyboard_mouse_worker(void*) {
    notify("ProCon 0.3: Independent keyboard and mouse readers.");

    for(unsigned i=0;i<2;++i) {
        int result=scePthreadCreate(
            &reader_threads[i],
            0,
            boot_reader,
            (void*)(uintptr_t)i,
            i?"procon-mouse":"procon-keyboard"
        );

        if(result) {
            error("Start input reader",result);

            __atomic_store_n(
                &reader_done[i],
                1,
                __ATOMIC_RELEASE
            );
        }
    }

    int tick=scePthreadCreate(
        &reader_threads[2],
        0,
        mouse_ticker,
        0,
        "procon-mouse-tick"
    );

    if(tick) {
        error("Start mouse ticker",tick);

        __atomic_store_n(
            &reader_done[2],
            1,
            __ATOMIC_RELEASE
        );
    }

    while(
        !__atomic_load_n(&reader_done[0],__ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&reader_done[1],__ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&reader_done[2],__ATOMIC_ACQUIRE)
    ) {
        sceKernelUsleep(10000);
    }

    __atomic_store_n(
        &kbm_done,
        1,
        __ATOMIC_RELEASE
    );

    return 0;
}
