# CPPWRF'yi kendi makinenizde doğrulayın

CPPWRF'nin temel iddiası şudur: doğrulanmış yapılandırmalarında çıktısı WRF v4.8.0'ın çıktısıyla bit bit aynıdır.
Buna bizim sözümüzle inanmanız gerekmez. Tek komut, CPPWRF'yi kendi Linux makinenizde kaynaktan derler, küçük bir
vaka kümesi için WRF'nin kendi çıktı dosyalarını herkese açık veri sürümünden indirir, vakaları çalıştırır ve her
değeri sıfır toleransla karşılaştırır. WRF derlemesi, Fortran derleyicisi ya da MPI gerekmez. İngilizce sürüm ve
tüm ayrıntılar: [VERIFY.md](../VERIFY.md).

```bash
git clone https://github.com/Xassemblianist/CPPWRF.git && cd CPPWRF
bash tools/verify/verify_my_machine.sh            # seçilmiş bütün vakalar
bash tools/verify/verify_my_machine.sh --quick    # yalnızca üç hızlı vaka
```

Son satır `RESULT: VERIFIED`, `RESULT: MISMATCH` ya da `RESULT: NOT VERIFIED` der; rapor
`build-verify/cppwrf_verify_report.txt` dosyasına yazılır.

## Ne kanıtlar

- Her vakada CPPWRF, WRF'nin çalıştığı girdilerle çalışır ve `wrfout` dosyaları WRF'ninkilerle karşılaştırılır: WRF
  dosyasındaki her değişken, vakanın sonuna kadar her çıktı zamanı, türler ve öznitelikler.
- Tolerans sıfırdır: bir değer ancak bitleri aynıysa geçer; NaN yalnızca NaN'a eşittir, -0 ile +0 farklıdır.
- `VERIFIED` sonucu, sizin makinenizde derlenip çalışan bu vakalar için geçerlidir; her namelist için değil.
  Doğrulanmış yapılandırmalar [STATUS.md](../STATUS.md) ve [FP32_IDENTITY.md](../FP32_IDENTITY.md) içindedir.

Vakalar: iki ideal vaka (2 boyutlu yoğunluk akıntısı, 3 boyutlu süper hücre), tam fizik paketiyle 1 saatlik
gerçek veri tahmini (FP64 ve FP32), iki yönlü iç içe alan (iki alanın çıktısı 3 ana alan adımı boyunca her ana alan
adımında), WRF'nin kendi `wrfrst` dosyasından yeniden başlatma ve hızlı vakalardan biri olarak WRF real\*4'e karşı
yenilenmiş MM5 yüzey katmanı, Noah ve YSU ile 1 saatlik bir FP32 vakası (P1). Liste ve veri boyutları:
`bash tools/verify/verify_my_machine.sh --list`.

## Koşullar

- WRF referansları: WRF v4.8.0, gfortran 14.2, Debian 13 (glibc 2.41), tek süreç, Intel işlemci.
- Sizin derlemeniz: x86-64 Linux ve GNU derleyicileri (doğrulanmış derlemeler g++ 14.2 ile; g++ 11-14 çalışır).
- CPU FP64 derlemesi makinenizin glibc matematik kitaplığını çağırır; belirtilen sistem glibc 2.41'dir. Başka bir
  glibc sürümünde rapor FP64 vakalarını "belirtilen koşulların dışında" diye işaretler: orada eşleşme yine
  geçerlidir, fark ise iddiayla çelişmez. Belirtilen koşullarda denemek için Debian 13 kapsayıcısını kullanın
  ([VERIFY.md](../VERIFY.md#in-a-clean-container)).
- CPU FP32 derlemesi x86-64'te glibc sürümünden bağımsızdır.
- Intel ve AMD işlemciler aynı sonucu verir.

## Gerekenler

x86-64 Linux, yaklaşık 8 GB boş disk (araç başlamadan denetler: bütün vakalar için yaklaşık 7 GB,
`--quick` için 4 GB, `--gpu` için 10 GB), github.com'a ağ erişimi (araç her 2 GB bellek için bir derleme işi başlatır;
ölçülen koşular 16 GB bellekli makinelerdeydi). İndirme: bütün vakalar için 1,35 GB,
`--quick` için 64 MB. 4 işlemcili bir makinede temiz bir kapsayıcıdan sonuca kadar yaklaşık 28 dakika sürer (iki
derleme 10-11'er dakika, vakalar 5-6 dakika). Debian 13 ya da Ubuntu 24.04'te:

```bash
sudo apt-get install -y build-essential cmake libnetcdf-dev libhdf5-dev zlib1g-dev python3 python3-numpy python3-netcdf4 git ca-certificates
```

Araç önce bunları denetler, eksik olanları listeler ve durur; hiçbir şey kurmaz ve yalnızca çalışma dizinine yazar.

## Araç reddeder, "geçti" demez

`NOT VERIFIED` (çıkış kodu 2), aracın hüküm veremediği anlamına gelir. Nedenleri: eksik bir gereksinim, başarısız
derleme, çalıştırıldığı derleme türüne uymayan ya da kaynak ağacının commit'inden derlenmemiş bir ikili
(`cppwrf --version`), eksik ya da sha256'sı tutmayan veri, atlanan ya da sonuç vermeyen vaka, beklenenden az
karşılaştırma ya da vaka listesinde belirtilmeyen bir değişkeni karşılaştırma dışı bırakan bir karşılaştırma.
`MISMATCH` (çıkış kodu 1): bir vaka çalıştı ve WRF'den farklı. Yalnızca çıkış kodu 0
`VERIFIED` demektir. `CPPWRF_*` ortam değişkenleri derleme ve vakalar için temizlenir ve raporda adlarıyla yazılır;
`--cmake-arg` derlemenin kimliğini (`CPPWRF_DOUBLE`, `CPPWRF_ENABLE_CUDA` vb.) değiştiremez.

## Sonucu bize gönderin

Sonuç ne olursa olsun duymak isteriz. `build-verify/cppwrf_verify_report.txt` dosyasını <omer@cppwrf.org> adresine
gönderin ya da <https://github.com/Xassemblianist/CPPWRF/issues> üzerinden bildirin. Raporda işletim sistemi,
işlemci modeli ve araç zinciri sürümleri bulunur; makine adı, kullanıcı adı ya da dizin yolu bulunmaz (araç çalışma
dizinini `<work>`, kaynak ağacını `<source>`, ev dizinini `~`, diğer yolları dosya adıyla yazar). `build-verify/logs`
günlükleri tam yolları içerir; herkese açık bir bildirime eklemeden önce göz atın.
