# Change Log
All notable changes to this project will be documented in this file.
This project uses the changelog in accordance with [keepchangelog](http://keepachangelog.com/). Please use this to write notable changes, which is not the same as git commit log...

## [unreleased][unreleased]
 - **LF reader più affidabile** (fix sicuri da RfidResearchGroup/ChameleonUltra, @mfcarroll): tre micro-fix che migliorano lettura e scrittura a 125 kHz, utili alle nostre feature LF ancora "DA VALIDARE". (1) #504: in reader mode il campo usa il quarzo HFXO invece dell'oscillatore RC interno — campo più accurato, permette di leggere sorgenti col proprio clock (es. emulazione PSK da un secondo Chameleon); l'HFXO viene rilasciato all'uninit. (2) #505: il decoder **Viking** si risincronizza (`manchester_reset`) quando va fuori fase — prima un decoder che partiva fuori fase non recuperava mai finché un disturbo del campo non lo resettava. (3) #506 (solo il sotto-fix del delay): l'attesa dopo l'accensione del campo prima di un comando T5577 passa da 1 ms a 4 ms (il T5577 ha bisogno di ~4 ms per alimentarsi), scritture T5577/PCF7931 più affidabili. NON portata la pausa dell'advertising BLE di #506: per la nostra app (connessa via BLE) sarebbe un no-op e richiederebbe modifiche invasive alla command map. DA VALIDARE su hardware.
 - **PCF7931 lettura E scrittura on-device** (portate dal PR #575 di augustozanellato, GPL-3.0): il firmware decodifica la trasmissione del tag sul dispositivo (CDP, majority-vote, blocchi numerati da block 1, comando 3022 con payload vuoto) e programma in modalità bytewise con frame PWM accurato al periodo di portante e verifica read-after-write (comando 3024, richiesta block|byte|dato|flag|password, risposta col blocco riletto). Adattamento per la RAM di questo fork: la portante prima del frame è suonata come sequenza PWM ripetuta (non memorizzata) e il buffer del frame (~10 KB) overlaya il workspace HF (LF/HF mai attivi insieme), quindi la scrittura entra senza RAM extra e anche con password. L'app scrive un blocco come 16 scritture byte verificate. DA VALIDARE su carta PCF7931 reale (conviene girare l'antenna del Chameleon; il firmware prova più larghezze di gap).
 - **LF AWID e Paradox** (lettura + emulazione + clone su T5577), portati da igor-rog/ChameleonUnleashed (GPL-3.0). FSK2a RF/50. Tipi tag AWID (203) / PARADOX (204); comandi SCAN 3017/3026, WRITE_T55XX 3025/3027, SET/GET_EMU 5014-5017. DA VALIDARE su device.
 - **Fix EM410x reader** (da RfidResearchGroup/ChameleonUltra #572): dopo un intervallo Manchester non valido il decoder ora azzera anche la fase del demodulatore, non solo il frame. Prima un EM4100 valido subito dopo un disturbo veniva perso per il resto della scansione o riconosciuto come Electra. Vale anche per il nostro ricevitore LF a cattura inviluppo.
 - **Fix FM11RF08S static-encrypted-nonce** (da RfidResearchGroup/ChameleonUltra #560): `MF1_ENC_NESTED_ACQUIRE` (2014) tratta `sector_count` come CONTEGGIO (non indice di fine) e salva i settori in ordine di acquisizione. Con `starting_sector > 0` prima tornava dati di altri settori o memoria non inizializzata. L'app usa sempre `starting_sector = 0` (comportamento invariato); il fix rende corretto l'uso parziale. Formato sul filo invariato.
 - **Fix esaurimento flash / watchdog reset durante scritture slot ripetute** (da RfidResearchGroup/ChameleonUltra #571 e #519, @adrian-stepien): `fds_read_sync` ora chiude SEMPRE il record (anche in caso di successo) — un record lasciato aperto impediva al garbage collector FDS di recuperare la sua pagina, riempiendo la flash dopo molti cambi slot; `fds_gc_sync` alimenta il watchdog a ogni operazione flash completata (il GC segnala la fine solo a passata conclusa, che poteva superare il watchdog e resettare a metà scrittura); `bsp_wdt_feed` ignora i feed prima dell'init del watchdog. `SET_SLOT_DATA_DEFAULT` ora ritorna `STATUS_FLASH_WRITE_FAIL` (non `NOT_IMPLEMENTED`) quando fallisce, perché ogni tipo valido ha una factory. Lato app i comandi che scrivono in flash usano un timeout di 30 s (come la CLI di riferimento).
 - **Fix wake timeout nei device settings** (da RfidResearchGroup/ChameleonUltra #580, @mfcarroll): `GET_DEVICE_SETTINGS` include di nuovo il `sleep_timeout` (in secondi) come ultimo byte della reply. I client che leggono solo i byte precedenti restano compatibili (reply più lunga di un byte).
 - **Emulazione FM11RF08S "static encrypted nonce"** (da RfidResearchGroup/ChameleonUltra #553, @cagliostro1991): nuovo bit di config per-slot (`nested_static_nonce`, al posto di un reserved: layout e dimensione struct invariati, record FDS compatibili). Quando attivo, in emulazione MIFARE Classic il nonce del nested-auth diventa fisso (01 02 03 04) mentre il first-auth mantiene il `prng_type`: il nonce *cifrato* che il lettore osserva si ripete, riproducendo l'impronta anti-clone dell'FM11RF08S, così un'immagine copiata in uno slot non viene più rifiutata dai lettori che controllano quel profilo. Comandi 4047/4048 (GET/SET). Diverso e complementare al nostro #560 (lato reader). Lato app esposto in ChameleonKit (`EmulationSlots.nestedStaticNonce`). DA VALIDARE su lettore reale.
 - **HID Prox: letture più affidabili + limiti formati corretti** (fix sicuri da RfidResearchGroup/ChameleonUltra #578, @mfcarroll): il decoder ora conferma ogni carta con un secondo frame identico (molti formati HID Prox non hanno bit di parità: un singolo bit ribaltato veniva letto come un'altra carta). Corretti i limiti dei campi di Check Point (CN), Optus e Smartpass (FC) e ACTProx (OEM al posto di issue level), così le carte valide di questi formati non vengono più rifiutate. NON portata la memorizzazione dei bit raw di #578 (cambia il formato slot e collide con gli ID comandi Paradox del fork). DA VALIDARE su carta HID Prox reale.
 - **Password T55xx opt-in** (da RfidResearchGroup/ChameleonUltra #502, @mfcarroll/@naaraxi): i comandi di clone LF non mettono più una password sul T5577 a meno che non venga richiesta. Prima tutte le `T5577_*_CONFIG` includevano `T5577_PWD`: ogni clone (EM410x, Electra, HID Prox, AWID, Paradox, IOProx, Viking, PAC, Jablotron, IDTeck) bloccava silenziosamente il tag con la chiave 20206666, rendendolo illeggibile/riscrivibile da altri tool. Ora `T5577_PWD` è tolto dalle config e i comandi `*_WRITE_TO_T55XX` accettano un byte di flag opzionale in coda (0x01 nessuna password, 0x02 imposta la key data come password); senza il byte non viene impostata alcuna password. Le vecchie key (20206666 inclusa) sono comunque provate, così i tag bloccati dalle versioni precedenti restano riscrivibili. Nuovo comando 3029 (`LF_T55XX_WRITE_FEATURES`) per annunciare la feature. Lato app il default è senza password, con parametro `password` opzionale. DA VALIDARE su T5577 reale.

## [v2.4.0-typeb.1][2026-11-25]
 - **Emulazione a 16 slot con polling su campo**: migrazione config v8→v9, i client vedono tutti i 16 slot (fix `GET_SLOT_INFO`/`GET_ENABLED_SLOTS` e dell'FDS per gli slot 8-15), `nfc_poll` che cicla gli slot abilitati quando un lettore porta il campo (stop-on-select), LED slot attivo, comandi polling/A+B reboot. Ispirato a Mazha0309 (vedi `docs/CREDITS.md`).
 - **Emulazione ST25TB512-AT / SRI512 (NFC-B)**: il Chameleon fa da tag ISO14443-B e risponde a un lettore (risposta BPSK 847,5 kHz bit-bang su `HF_ANT_SEL`, RX dall'ADC del RC522 via SPIM3/DMA, dentro radio-timeslot SoftDevice). Sottosistema RF **vendorizzato da [SecLabz/ChameleonUnleashed](https://github.com/SecLabz/ChameleonUnleashed)** (GPL-3.0, vedi `docs/CREDITS.md`). Validato col Flipper Zero: legge l'ST25TB emulato (UID e blocchi caricati via comando 2064, immagine 77 byte). Solo la variante ST25TB512-AT. La lettura/scrittura ST25TB (reader) resta invariata.
 - **LF**: lettura PCF7930/7931 e T55xx via cattura inviluppo SAADC + demod lato host; comando generico `LF_RAW_SCAN` (3033) e `EM4X05_LOGIN` (3034) per attacco a dizionario; scrittura PCF7931 (downlink, **timing da calibrare su hardware**).
 - Tooling build/flash firmware su macOS (vedi `firmware/BUILD_FLASH_MACOS.md`, `firmware/PCF7931_STATUS.md`).
 - Note oneste: emulazione ST25TB solo ST25TB512-AT; scrittura PCF7931 e demod T55xx non ancora calibrate su carte reali; il completamento di una lettura durante il polling dipende dal lettore (un lettore a transazione singola funziona meglio di uno a polling continuo).

## [v2.3.1][2026-11-21]
 - BLE: tighter connection interval (15-30ms, was 20-75) and faster first parameter update for much higher throughput on bulk reads
 - Fix reset when BLE bonds are deleted while connected (@mfcarroll)
 - Fixed ISO14443-4 (T=CL) tag emulation silently truncating any received command of 32+ bytes (e.g. an EMV GPO with a full PDOL): `nfc_tag_14a_unwrap_frame` returned the data-bit count as `uint8_t`, wrapping it mod 256 (@whitewhidow)

## [v2.3.0][2026-10-24]
 - Added Farpointe/Pyramid LF protocol support: read and emulate (FSK2a, RF/50)
 - Fix CLI non-interactive help and add one-shot `--command` flag; gate hardware acquisition test on `CHAMELEON_PORT` env var (@melxusgid)
 - Fix wrong data reported by hf 14a sniff on frames containing more than 7 parity bits (@DidierA)
 - Added MIFARE Ultralight C authentication and emulation (@Foxushka)

## [v2.2.0][2026-07-04]
 - Added Jablotron LF protocol support: read, emulate and T55xx clone (@midlan)
 - Fix battery level never reaching 100% on fully charged devices by calibrating the battery curve to the conservative lower bound of the settled full-charge range (`4160-4190 mV`), and add a recommended battery calibration procedure.
 - Added an extended battery info command so `hw battery` can report a qualitative battery condition hint (`excellent`, `good`, `fair`, `low`, or `critical`) while staying compatible with older firmware.
 - Battery screen now uses the same health state on-device by coloring the battery bar and blinking for `low` and `critical` states.
 - Added IDTECK LF protocol support: tag emulation (PSK1 RF/32) and T55xx clone. No reader path yet; PSK demodulation on the envelope-only receive chain is left for a follow-up.
 - Added PAC/Stanley LF protocol support: read, emulate and T55xx clone (@kevihiiin, @danieltwagner)
 - Fix firmware application USB serial number (@taichunmin)
 - Added ioProx LF protocol support (read, emulate and T55xx clone)
 - Added `hf mfu nfcimport` to import Flipper Zero `.nfc` files into MFU/NTAG emulator slots, with `--amiibo` flag for automatic PWD/PACK derivation (@fmuk)
 - Added commands to dump and clone Mifare tags
 - Fix bad missing tools warning (@suut)
 - Fix for FAST_READ command for nfc - mf0 tags
 - Rewrite of the dynamic and static locks logic for NTAG213, NTAG215 and NTAG216; we shouldn't take into account the block lock bits
 - Fixed an issue where we wouldn't be able to change CFG0 and CFG1 for NTAG213, NTAG215 and NTG216 once a password was added even if the cfg bit was reset.
 - Fix for static nested key recovery (@jekkos)
 - Fix LEDs being stuck on after battery check (@suut)
 - Add TCP support for the CLI (@suut)
 - Fix build on Android in Termux (@suut)
 - Fix the issue where some reader cause CU to enter a strange state (@xianglin1998)
 - The transmission performance of USB has been improved (@xianglin1998)
 - Added cmd for set mf1 config 'field_off_do_reset' (@xianglin1998)
 - Fix Windows build (@suut)
 - Added `hf 14a config` to deal with badly configured cards (@azuwis)
 - New Symmetrical LED Animation Mode and Improved Minimal Mode (@WillyJL)
 - Fixed formatting returned keys by static and staticnested (@triplesprawl)
 - Fix MF1 state reset logic and access control conditions (@unkernet)
 - Added support for SEOS credentials (@aaronjamt)

## [v2.1.0][2025-09-02]
 - Added UV, formatter and linter. Contribution guidelines. (@GameTec-live)
 - Extend max packet data size from 512 to 4096 bytes (@Foxushka)
 - HID Prox support (@TeCHiScy)
 - `hf mf elog --decrypt` skip records with found keys (@taichunmin)
 - Added cmd for fetching all slots nicks (@Foxushka)
 - Added `hf mf senested` for recovering keys from static encrypted cards via backdoor (https://eprint.iacr.org/2024/1275) (@Foxushka)
 - Added cmd for faster bulk key checking on one block (~33 keys per second) (@Foxushka, @taichunmin)
 - Added cmd to acquire nonces for static encrypted cards via backdoor (@Foxushka) 
 - Added `firmware/docker-compose.yml` to build firmware in local docker (@taichunmin)
 - Added cmd to acquire nonces for hardnested(Protocol doc need update) (@xianglin1998)
 - Added command to check keys of multiple sectors at once (@taichunmin)
 - Fixed unused target key type parameter for nested (@petepriority)
 - Skip already used items `hf mf elog --decrypt` (@p-l-)
 - Parallelize mfkey32v2 processes called from CLI (@p-l-)
 - Added support for mifare classic value block operations (@taichunmin)
 - Added regression tests (@doegox)
 - Changed git version to version tag instead of dev tag (@taichunmin)
 - Fixed 14A emulate bug and MF1 emulate bug (@spp2000 and @xianglin1998)
 - Fixed `hf 14a raw` command raising `AttributeError` (@augustozanellato)
 - Fixed ATS handling in tags that NAK RATS (@augustozanellato)
 - Changed battery level curves based on experimental measures (@spp2000)
 - Added multithreading on Nested and StaticNested (@xianglin1998)
 - Fixed factory reset hanging (@augustozanellato)
 - Changed fds_write_sync to take length in bytes instead of next multiple of 4 (@doegox)
 - Fixed field LED when LF reading and HF cloning (@doegox)
 - Added renaming of slot into "cloned" when having cloned an ID/UID with a button (@doegox)
 - Fixed spurious LED in battery level, assigned battery level to long press B (@doegox)
 - Changed `hw slot list` to display LF ID & HF anticol data, and names in the --short version too (@doegox)
 - Added colors to CLI help (@doegox)
 - Changed massively CLI, cf https://github.com/RfidResearchGroup/ChameleonUltra/issues/164#issue-1930580576 (@doegox)
 - Changed CLI help: lists display and now all commands support `-h` (@doegox)
 - Added button action to show battery level (@doegox)
 - Added GUI Page docs (@GameTec-live)
 - Changed CLI threads polling into blocking reads, to reduce CPU usage (@doegox)
 - Added support for timestamped comments in CLI via `rem`, `;`, `%` or `#` (@doegox)
 - Fixed watchdog trigger during `hw factory_reset` (@doegox)
 - Added PyInstaller support for CLI client (@augustozanellato)
 - Added proper Mifare Ultralight (original, C, EV1) / NTAG (213, 215, 216) emulation (@turbocooler).


## [v2.0.0][2023-09-26]
 - Added `hw slot nick delete` and DELETE_SLOT_TAG_NICK (@doegox)
 - Changed APP_FW_VER now deduced from git tag vx.y.z (@doegox)
 - Changed initial button wakeup from 4 to 8 seconds (@aramova)
 - Added MIFARE Ultralight reading features (@FlUxIuS & @doegox)
 - Fixed MF1 write mode SHADOW was not preserved properly (@doegox)
 - Changed field LED now active also in reader mode to indicate that reader is powering the field (@doegox)
 - Changed slot enabled logic: now we have separate enabled_hf and enabled_lf, changed GET_ENABLED_SLOTS and SET_SLOT_ENABLE (@doegox)
 - Changed tag type enum to be ready for new types, changed stored slotConfig and GET_SLOT_INFO (@doegox)
 - Added HF14A_RAW and its support in `hf 14a raw` (@xianglin1998)
 - Removed MF1_DETECT_DARKSIDE (@doegox)
 - Added MF1_STATIC_NESTED_ACQUIRE and its support in `hf mf nested` (@xianglin1998)
 - Changed `hf 14a scan`: Automatically send RATS to 14443-4a tags (@augustozanellato)
 - Changed Darkside: use LEDs for visual feedback of attack progression (@doegox)
 - Changed Darkside: longer RF field off for reset and longer CLI timeout (@doegox)
 - Fixed Darkside: parity byte-to-array bug made it low probability to succeed (@doegox)
 - Changed `hw detection decrypt` show progression and remove duplicate keys (@doegox)
 - Changed dynamic cmd_map_init() by static cmd_map initialization (@doegox)
 - Changed `hf slot list` to add clarity and colors (@doegox)
 - Changed `hf mf sim` and `hf mf info` to support ATS (still to be used in actual emulation) (@doegox)
 - Changed `hf mf eload` and `hf mf eread`: uploads/downloads are now 30x faster (@doegox)
 - Changed CLI HF14AInfo logic merged inside HF14AScan for more consistent display of the results (@doegox)
 - Added guessed type information for NXP tags, and reorganization of HF information part. (@FlUxIuS)
 - Changed `hw raw` to detail status message (@doegox)
 - Changed CLI to query capabilities on connect, not on every single command if device does not support get_device_capabilities (@doegox)
 - Changed CLI to not instanciate ChameleonCMD on every single command (@doegox)
 - Changed massively the protocol and its handlers for more consistency and easier maintenance and future dev (@doegox)
 - Added `hf settings blepair` command to get and set ble pairing enable state, and default disable ble pair (@xianglin1998)
 - Added `hf mf info` command to get UID/SAK/ATQA from slot (@Foxushka)
 - Added `hw raw` to send raw command to Chameleon (@Foxushka)
 - Added command to fetch all available commands from Chameleon and test if Chameleon supports it (@Foxushka)
 - Fixed ChameleonLite emulation bug (@spp2000)
 - Fixed MFC emulation issues with OEM readers, also temporarily disabling NFC_MF1_FAST_SIM (@xianglin1998)
 - Fixed Chameleon crash during BLE pairing (@Foxushka)
 - Fixed CLI takes into account Lite refusing to enter Reader mode (@doegox)
 - Added BLE Security support (@xianglin1998)
 - Added `hw settings blekey` to get and set ble connect key (@xianglin1998)
 - Added `hw ble bonds clear` to delete all ble bonds (@xianglin1998)
 - Fixed argument completion bug inserting additional hyphens (@szymex73)
 - Fixed device address not the same within app (@taichunmin)
 - Added initial version of the user guides (@GameTec-live)
 - Added support for pasting several command lines at once with prompt_toolkit (@doegox)
 - Added support for interrupting sleep sequence with a button press during animation (@doegox)
 - Fixed logs corruption and app reset on FDS write, added logs flush on sleep (@doegox)
 - Added support for long-press of buttons (@nemanjan00)
 - Changed `hw slot delete`, now it can always delete from slot (@augustozanellato)
 - Changed CI pipeline (@augustozanellato)
 - Added offline copy EM card uid for btnpress (@nemanjan00)
 - Added offline copy ic card uid for btnpress (@xianglin1998)
 - Added `hw settings btnpress` to get and set button press function (@xianglin1998)
 - Added `hw battery` to get battery information (@xianglin1998)
 - Added `hw slot delete` to delete HF or LF out of a HF+LF slot (@augustozanellato)
 - Changed CLI prompt autocompletion, saved history and internal cmd registration (@szymex73)
 - Fixed SDK NFC IRQ handler busy loop (@doegox)
 - Added `hf mf eread` to download slot dump to file (@domints)
 - Added `lf em sim get` and old `lf em sim` is now `lf em sim set` (@domints)
 - Changed MF1 command ids (@domints)
 - Changed nonce randomness on nested auth for hardnested attack (@Foxushka)
 - Added commands to configure MF1 emulation magic modes and more (@Foxushka)
 - Added `hw factory_reset` to wipe user data (@augustozanellato)
 - Changed slot nickname encoding gbk -> utf8 (@doegox)
 - Added 5-second watchdog (@doegox)
 - Added option to enable NRF_LOG UART on SWO pin (@doegox)
 - Added `hw slot list` (@Foxushka)
 - Added `hw version` (@nemanjan00 and @augustozanellato)
 - Fixed data sanity check in MF1 emulation (@sgnusov)
 - Fixed settings/dumps/nicks data corruption in flash (@doegox)
 - Fixed slot LED on button wake-up (@doegox)
 - Added support for init, reset and migrate settings (@augustozanellato)
 - Added support to save settings in flash (@domints)
 - Added `hw settings animation` to configure startup animation (@domints)
 - Fixed compilation warnings from SDK (@doegox)
 - Changed TagSenseType, TagSpecificType and SlotNumber enums (@F9Alejandro and @doegox)
 - Added support for 7-byte UID MF1 emulation (@xianglin1998)
 - Added high perf MF1 emulation (@xianglin1998)
 - Added udev rules file (@iceman1001)
 - Added documentation to use BlackMagicProbe out of ST-Link and show RTT NRF_LOG (@doegox)
 - Added `hw chipid` and `hw address` (@gentilkiwi)
 - Added helper scripts to enter DFU from USB or BLE and flash over DFU (@doegox)
 - Fixed recv thread exception after `hw dfu` (@doegox)
 - Fixed entering sleep after BLE disconnection (@doegox)
 - Added ChameleonLite and ChameleonUltra hardware resources (@xianglin1998)
 - Added NTAG21x emulation support (@ca1e)
 - Fixed LF EM410x emulation (@doegox)
 - Added automatic file format detection in `hf mf eload` (@GameTec-live)
 - Fixed CLI exit exception (@doegox)
 - Added CI pipeline, producing DFU packages (@augustozanellato)
 - Added docker toolchain (@augustozanellato)
 - Added automatic port detection (@GameTec-live)
 - Added GET_MF1_DETECTION_STATUS (@Foxushka)
 - Fixed compilation errors with GCC 12 (@Foxushka)
 - Added documentation for JLink (@xianglin1998)
 - Added support for ST-Link and debugging documentation (@derGraph)

## [v1.0][2023-06-06]
