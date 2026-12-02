# FPGA Tabanlı Sabit Noktalı (Fixed-Point) Radar Alıcı Filtreleri — Teknik Rapor

## 1. Giriş ve Donanım Odaklı Radar Filtreleme
Modern dijital darbe-Doppler radarlarında yüksek hızlı ADC'den (ör. `160–500 MSPS`) gelen geniş bantlı I/Q örneklerini doğrudan tek katlı uzun bir FIR filtreyle işlemek yüzlerce FPGA DSP48 çarpıcı dilimi tüketir. Bunun yanı sıra kayan noktalı (IEEE-754) aritmetik yerine sabit noktalı (**Qm.n Fixed-Point**) aritmetiğe geçildiğinde **katsayı nicelemesi**, **CIC geçiş bandı çökmesi (droop)** ve **kesme (truncation) kaynaklı sıfır-Doppler DC sapması** radarın yan kulakçık ve yanlış alarm performansını doğrudan belirler. Bu projede çok katlı **CIC + Droop Kompanzasyon FIR + Transpose-Form Pipelined FIR** zinciri sentezlenebilir **Verilog-2001 RTL**, **bit-doğruluklu C++17 emülatörü** ve **Python tasarım paketi** ile geliştirilmiştir.

---

## 2. Donanım Mimarisi ve Tasarım Denklemleri

### 2.1 Hogenauer CIC Desimasyon Filtresi ve İkiye-Tümleyen Taşma Güvenliği
Çarpıcısız $N=4$ katlı, $R=8$ seyreltmeli, $M=1$ fark gecikmeli CIC filtresinin transfer fonksiyonu:
$$H_{\mathrm{CIC}}(z) = \left(\frac{1 - z^{-RM}}{1 - z^{-1}}\right)^N$$
İntegratör katları birim çember üzerinde kutup içerdiğinden her saat darbesinde taşma (overflow) yapar; ancak **Hogenauer Teoremi** gereği tüm integratör ve tarak (comb) yazmaçları ikiye-tümleyen (two's-complement) modüler aritmetikle tam olarak:
$$B_{\mathrm{acc}} = B_{\mathrm{in}} + \lceil N \log_2(RM) \rceil = 16 + 4 \times 3 = \mathbf{28\text{ bit}}$$
genişliğinde seçildiğinde, ara taşmalar tarak fark katlarında matematiksel olarak **sıfır veri kaybıyla** çözülür.

### 2.2 En-Küçük-Kareler (`firls`) Ters-Sinc Droop Kompanzasyonu
4 katlı CIC filtresi radar işaret bandı kenarında ($0.22 f_{s,\mathrm{decim}}$) **`-2.76 dB`** genlik çökmesi yaratır (bu çökme darbe sıkıştırmada yan kulakçıkları yükseltir). Seyreltilmiş düşük hızda (`20 MSPS`) çalışan 21-tap `Q2.14` ters-sinc kompanzasyon filtresi ile geçiş bandı dalgalanması **`±0.013 dB`** seviyesine indirilmiştir.

### 2.3 Neden Direct-Form Yerine Transpose-Form Pipelined FIR?
Direct-Form FIR yapısında $L=32$ çarpıcının çıkışlarını tek çevrimde toplamak derin bir toplayıcı ağacı (adder tree) gerektirir ve yüksek saat frekanslarında ($>250\text{ MHz}$) zamanlama ihlaline (setup violation) yol açar. `rtl/fir_transpose_pipelined.v` modülünde kullanılan **Transpose-Form** mimaride ise her çarpıcı çıkışı bir önceki yazmacın çıkışıyla tek bir 40-bit toplayıcıda toplanır; böylece kritik yol **tek bir Xilinx DSP48E1/E2 MAC hücresine** iner.

---

## 3. Sabit Noktalı Niceleme, Yuvarlama ve Kaynak Analizi Sonuçları

### 3.1 Kelime Uzunluğu (Bit-Width) ve Yan Kulakçık / Durdurma Bandı Tavanı
64-tap `-84.2 dB` referans radar kanal filtresinde sabit noktalı kelime uzunluğu taraması:
* **8-bit (`Q1.7`):** `SQNR = 48.51 dB`, durdurma bandı **`-38.46 dB`** seviyesinde bozulur.
* **10-bit (`Q1.9`):** `SQNR = 60.47 dB`, durdurma bandı **`-49.68 dB`**.
* **12-bit (`Q1.11`):** `SQNR = 72.56 dB`, durdurma bandı **`-59.80 dB`**.
* **14-bit (`Q1.13`):** `SQNR = 84.40 dB`, durdurma bandı **`-73.88 dB`**.
* **16-bit (`Q1.15`):** `SQNR = 97.21 dB`, durdurma bandı **`-82.33 dB`** (Float64 sınırına `1.8 dB` yakınlıkta!).

### 3.2 Kesme (Truncation) vs. Yakınsak Çifte Yuvarlama (Convergent Round-Half-to-Even)
DSP48 40-bit akümülatör çıkışını 16-bit'e indirirken alt bitlerin doğrudan atılması (`truncation`), ortalama **`-0.4997 LSB`** DC kayması ve spektrumda **`-96.33 dBFS`** gücünde yapay bir **sıfır-Doppler DC çizgisi (spur)** üretir. Tasarlanan **Convergent Round-Half-to-Even** donanım mantığı ortalamayı **`-0.00015 LSB`**'ye düşürerek sıfır-Doppler DC çizgisini **`-165.91 dBFS`**'e (**`69.6 dB` bastırma**) indirir ve çıkış SQNR değerini `+6.08 dB` artırır (`88.33 -> 94.41 dB`).

### 3.3 Uçtan Uca Bit-Doğruluklu Doğrulama ve Çarpıcı Tasarrufu
* **Python Golden vs. C++17 RTL Emülatörü:** `4,096` giriş örneği (`512` seyreltilmiş karmaşık I/Q çıkışı) boyunca maksimum fark **`0 LSB`** (`0` hatalı örnek).
* **Uçtan Uca Zincir SQNR:** IEEE-754 Float64 referans zincire kıyasla **`80.13 dB`**.
* **Donanım Çarpıcı Yükü:** Tek katlı doğrudan 256-tap FIR (`81,920 MMAC/s`) yerine çok-hızlı CIC + Kompanzasyon + Kanal FIR mimarisi (`2,120 MMAC/s`) ile **`%97.4` çarpma-toplama tasarrufu** (polifaz FIR'a göre `%79.3` tasarruf) sağlanmıştır.

---

## 4. Yeniden Üretim ve RTL Sentez Komutları
* Golden vektör üretimi, C++17 0-LSB doğrulaması ve grafikler: `python python/run_experiments.py`
* Birim testler: `python -m unittest discover -s tests -v` (4/4 test başarılı)
* Xilinx Vivado sentez betiği: `vivado -mode batch -source fpga/run_vivado_synth.tcl`
