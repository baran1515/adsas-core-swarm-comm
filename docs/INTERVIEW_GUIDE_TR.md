# A.D.S.A.S. Core — Mülakat ve Teknik Özet Rehberi

Bu not, depodaki her çekirdek modülü kendi sözlerinle net ve dürüst anlatabilmen için hazırlanmıştır.

## 1. Neden Binary Protokol ve CRC16?
- **`include/adsas/protocol.h`:** 12 B başlık (`0xAD` magic, versiyon/tip, `src`, `dst`, `seq`, `len`, `t_ms`) + yük + 2 B CRC16-CCITT (`0x1021`).
- Heartbeat çerçevesi **`31 B`** (`12 + 17 + 2`), aynı alanların JSON eşdeğeri **`184 B`** (`tools/packet_size.py` → `5.9x` daha küçük).
- `#pragma pack(push, 1)` + `_Static_assert` ile yapı boyutları derleme anında kilitlenir; serileştirme açık little-endian yardımcı fonksiyonlarla yapılır (`put_u16`, `put_u32`).
- Konumlar `float` yerine **desimetre cinsinden tam sayı** taşınır (`int32_t x_dm, y_dm`) — gömülü mikrodenetleyicide FPU gerektirmez.

## 2. Stream Parser Nasıl Senkronize Olur?
- TCP veya UART seri hat paket sınırı korumaz; baytlar parçalı ya da gürültülü gelebilir.
- `adsas_parser_push()` her baytı okur: `0xAD` arar, versiyon ve `len <= 64` kontrol eder, CRC16 uyuşmazsa `parser_resync()` ile arabellekteki **bir sonraki `0xAD`** baytına kayar ve `crc_errors` / `bytes_dropped` sayaçlarını artırır.
- `tests/test_main.c` içindeki `test_parser_fuzz_and_burst()` gürültü ve bozuk CRC baytları arasına tüm 4 mesaj tipinden 40 geçerli çerçeve karıştırarak kurtarmayı test eder.

## 3. Arıza Tespiti, İzolasyon Koruması ve Deterministik Dağıtım
- Her düğüm 200 ms’de bir `HEARTBEAT` yollar; 1000 ms (5 kayıp heartbeat) sessizlikte düğüm `SUSPECT` olur.
- **İzolasyon koruması:** Düğüm hiçbir eşini duyamıyorsa “sürü düştü” demek yerine “kendi linkim bozuldu (jamming)” varsayar ve kendi rotasına devam eder.
- **Koordinatör:** Canlı ve şüpheli olmayan en küçük ID’dir (ek seçim mesajı gerekmez).
- **Yeniden dağıtım (`adsas_plan_reassign`):** Kayıp düğümün bitirilmemiş hücreleri mesafe + yük dengeleme maliyetiyle dağıtılır; tüm düğümler aynı FNV-1a **plan hash** değerini hesaplar (`CONSISTENT` / `MISMATCH`).
- **Geri katılma (`NODE_JOIN` / `adsas_plan_rejoin_select` + `adsas_plan_rejoin_apply`):** Linki düzelen düğüm geri geldiğinde koordinatör en çok kalan iş yüküne sahip düğümün son hücrelerinin yarısını deterministik olarak devreder ve `epoch` artırılır.

## 4. Dürüst Sınırlamalar (Mülakatta Söylemen Artı Puan!)
- Bu bir **simülasyon projesidir** (Gazebo + ArduPilot SITL + POSIX TCP mesh); gerçek uçuş veya RF saha testi değildir.
- Gerçek 433/915 MHz telsiz mesh’inde TCP yerine yayın tabanlı UDP/özel katman kullanmak gerekir (`include/adsas/transport.h` arayüzü bu geçişi kolaylaştırır).
- Tam `NODE_JOIN` durumunda eski `epoch`’ta kalmış bir düğüm için tam plan snapshot resync mesajı bir sonraki geliştirme adımıdır.
