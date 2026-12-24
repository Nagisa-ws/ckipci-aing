# PROPOSAL SKRIPSI

**PENGEMBANGAN SISTEM KENDALI PADA MISI PENDAKIAN ANAK TANGGA BERBASIS *PROXIMAL POLICY OPTIMIZATION* MENGGUNAKAN ROBOT *INVERTED PENDULUM***

Riki Nur Holis — NIM 163231036  
Program Sarjana Teknik Robotika dan Kecerdasan Buatan, Departemen Teknik  
Fakultas Teknologi Maju dan Multidisiplin, Universitas Airlangga, 2027

> Versi Markdown untuk cadangan. Gambar tidak disertakan; posisinya ditandai dengan [Gambar …]. Persamaan ditulis dalam LaTeX.

## DAFTAR ISI

- [BAB I PENDAHULUAN](#bab-i-pendahuluan)
  - [1.1 Latar Belakang](#11-latar-belakang)
  - [1.2 Rumusan Masalah](#12-rumusan-masalah)
  - [1.3 Tujuan Penelitian](#13-tujuan-penelitian)
  - [1.4 Manfaat Penelitian](#14-manfaat-penelitian)
  - [1.5 Batasan Masalah](#15-batasan-masalah)
- [BAB II TINJAUAN PUSTAKA](#bab-ii-tinjauan-pustaka)
  - [2.1 Penelitian Terdahulu](#21-penelitian-terdahulu)
  - [2.2 Robot *Inverted Pendulum*](#22-robot-inverted-pendulum)
    - [2.2.1 *Swing Arm Self-Balancing Robot*](#221-swing-arm-self-balancing-robot)
    - [2.2.2 *Center of Mass* dan *Center of Gravity*](#222-center-of-mass-dan-center-of-gravity)
    - [2.2.3 Momen Inersia](#223-momen-inersia)
    - [2.2.4 *Floating Stator Differential Mechanism*](#224-floating-stator-differential-mechanism)
  - [2.3 *Reinforcement Learning*](#23-reinforcement-learning)
    - [2.3.1 *Deep Reinforcement Learning*](#231-deep-reinforcement-learning)
    - [2.3.2 *Proximal Policy Optimization*](#232-proximal-policy-optimization)
    - [2.3.3 Gymnasium dan Stable-Baselines3](#233-gymnasium-dan-stable-baselines3)
  - [2.4 *Physics Engine*](#24-physics-engine)
    - [2.4.1 *Multi-Joint Dynamics with Contact* (MuJoCo)](#241-multi-joint-dynamics-with-contact-mujoco)
  - [2.5 *Electronic Peripherals*](#25-electronic-peripherals)
- [BAB III METODE PENELITIAN](#bab-iii-metode-penelitian)
  - [3.1 Lokasi dan Waktu Penelitian](#31-lokasi-dan-waktu-penelitian)
    - [3.1.1 Tempat Penelitian](#311-tempat-penelitian)
    - [3.1.2 Waktu Penelitian](#312-waktu-penelitian)
  - [3.2 Bahan dan Alat Penelitian](#32-bahan-dan-alat-penelitian)
    - [3.2.1 Bahan yang Digunakan](#321-bahan-yang-digunakan)
    - [3.2.2 Alat yang Digunakan](#322-alat-yang-digunakan)
    - [3.2.3 Variabel Penelitian](#323-variabel-penelitian)
  - [3.3 Prosedur Penelitian](#33-prosedur-penelitian)
    - [3.3.1 Identifikasi Masalah dan Studi Literatur](#331-identifikasi-masalah-dan-studi-literatur)
    - [3.3.2 Perancangan Desain Robot](#332-perancangan-desain-robot)
    - [3.3.3 Perancangan Elektronik](#333-perancangan-elektronik)
    - [3.3.4 Perancangan *Software*](#334-perancangan-software)
    - [3.3.5 Verifikasi Fungsionalitas Alat](#335-verifikasi-fungsionalitas-alat)
    - [3.3.6 Pengujian](#336-pengujian)
    - [3.3.7 Analisis dan Evaluasi](#337-analisis-dan-evaluasi)
  - [3.4 Jadwal Pelaksanaan](#34-jadwal-pelaksanaan)
  - [3.5 Rancangan Anggaran](#35-rancangan-anggaran)
- [DAFTAR PUSTAKA](#daftar-pustaka)

---

# BAB I PENDAHULUAN

## 1.1 Latar Belakang

Mobilitas merupakan syarat dasar agar robot dapat bekerja di lingkungan yang dirancang untuk manusia. Robot beroda banyak dipilih karena desainnya sederhana, relatif mudah dikendalikan, dan hemat energi (Wardana dkk., 2020), tetapi keunggulan tersebut terutama berlaku pada permukaan yang datar dan kontinu. Pada lingkungan yang tidak kontinu, robot beroda kurang lincah melewati rintangan seperti anak tangga (Chamorro dkk., 2024), dan anak tangga menjadi salah satu hambatan utama yang membatasi area jangkauan robot layanan dalam ruangan (Seo dkk., 2023). Upaya mengatasi hambatan ini umumnya memiliki risiko pada kompleksitas dimana robot humanoid memerlukan banyak aktuator sehingga rumit dan mahal, sedangkan robot beroda berbadan tinggi yang mampu menaiki tangga memerlukan mekanisme khusus yang menambah kompleksitas dan membutuhkan aktuator tambahan (Wardana dkk., 2020). Meskipun berbagai mekanisme telah dikembangkan, mulai dari berbasis kaki, *track*, roda-kaki, hingga *linkage* roda, robot pendaki tangga yang dominan di pasar belum tersedia (Seo dkk., 2023).

Robot pendulum terbalik (*inverted pendulum*) beroda menawarkan alternatif yang relatif sederhana. Karena hanya membutuhkan satu atau dua titik kontak dengan lantai, robot jenis ini dapat memiliki badan yang tinggi dan ramping sehingga mampu bergerak di lorong sempit dan menjangkau objek setinggi meja (Wardana dkk., 2019, 2020). Meskipun demikian, robot *inverted pendulum* tetap memerlukan mekanisme khusus untuk melewati tangga (Wardana dkk., 2020). Pada robot pendulum beroda dua, mekanisme tersebut berupa lengan ayun (*swing arm*) yang dipasang di antara roda dan badan untuk memindahkan pusat massa (*center of gravity*, COG) tanpa harus memiringkan badan secara curam dengan roda dan lengan yang digerakkan oleh satu aktuator melalui mekanisme diferensial berbasis sabuk dan puli sehingga strukturnya tetap sederhana (Wardana dkk., 2019). Sebagai perbandingan, robot beroda empat konvensional dapat menaiki tangga bertapak dalam bila diameter rodanya relatif besar terhadap tinggi anak tangga, tetapi harus berbadan pendek agar tidak terguling ke belakang (Wardana dkk., 2020). Keunggulan *inverted pendulum* berlengan ayun perlu dipahami sebagai kompromi antara kesederhanaan robot beroda dan kemampuan melewati diskontinuitas lantai, bukan keunggulan di semua aspek.

Permasalahan spesifik pada misi pendakian anak tangga terletak pada pengelolaan posisi COG terhadap sudut anak tangga. Pada robot *inverted pendulum* konvensional, COG harus digeser melewati sudut anak tangga dengan cara memiringkan badan, sehingga robot miring curam selama pendakian. Akibatnya, bila anak tangga berikutnya berada tepat setelah anak tangga yang baru dilewati, robot membutuhkan ruang yang lebar untuk menstabilkan kembali sikap longitudinalnya dan dapat kehilangan keseimbangan (Wardana dkk., 2019). Pada sebagian besar kasus, robot gagal memulihkan kestabilannya setelah naik karena kemiringan yang tinggi tersebut (Wardana dkk., 2020).

Robot berlengan ayun menyelesaikan pendakian melalui urutan gerak yang berbeda (Wardana dkk., 2019). Di permukaan datar, robot menyeimbangkan diri secara aktif dengan menjaga COG di atas titik kontak roda dan lantai; torsi motor pada kondisi ini kecil sehingga tidak cukup untuk mengangkat badan yang berat. Ketika roda menyentuh sudut anak tangga, rotasi roda tertahan sehingga torsi motor dapat meningkat tanpa memutar roda, dan peningkatan torsi tersebut membuat lengan mengangkat badan dan menggeser COG mendekati sudut anak tangga sementara COG tetap berada di antara dua titik kontak. Roda kemudian bergulir pada sudut anak tangga dengan COG dijaga di atas titik kontak tersebut, hingga robot berada di atas anak tangga dan keseimbangan dipulihkan seperti semula (Wardana dkk., 2019).

Secara mekanika, torsi yang dibutuhkan roda untuk naik bergantung pada massa total robot, jari-jari roda, dan tinggi anak tangga, dan pendakian hanya mungkin bila tinggi anak tangga lebih kecil daripada jari-jari roda; untuk anak tangga setinggi 120 mm, torsi motor yang dibutuhkan prototipe dua roda dengan jari-jari roda 0,254 m adalah 12,4 Nm (Wardana dkk., 2019). Pengaruh dimensi roda terhadap kelayakan pendakian juga ditekankan pada robot roda-kaki (Li dkk., 2025). Selain itu, besar torsi motor menentukan sudut kesetimbangan badan dan lengan ketika roda tertahan. Bila torsi yang dihasilkan pengendali terlalu kecil, lengan berhenti berputar pada sudut kesetimbangannya sebelum torsi mencapai nilai yang dibutuhkan untuk naik, sehingga pendakian gagal meskipun pengendali tersebut stabil di permukaan datar (Wardana dkk., 2019). Dengan demikian, sudut kemiringan badan dan sudut ayunan lengan berkaitan erat dengan kecukupan torsi selama proses pendakian.

Penelitian terdahulu pada topik ini dikembangkan oleh kelompok peneliti Universitas Hiroshima. Robot pendulum pendaki tangga berbasis mekanisme roda planetari diperkenalkan oleh Takaki dkk. (2013), tetapi rincian metode kendali, cara penalaan parameter, dan analisis stabilitas gerak pendakiannya baru diuraikan oleh Wardana dkk. (2019). Robot tersebut dikendalikan dengan pengendali umpan balik keadaan (*state-feedback*) disertai konstanta *feed-forward*, τm = −Kx + Kv, dengan variabel keadaan berupa sudut kemiringan badan, sudut lengan, kecepatan sudut keduanya, dan kecepatan sudut roda; Kv berfungsi mengatur kecepatan referensi robot. Gain umpan balik K ditentukan dengan metode penempatan kutub (*pole placement*) pada model dinamik yang dilinearisasi di permukaan datar, dengan letak kutub dipilih secara heuristik, lalu diperiksa kecocokannya terhadap syarat pendakian yang diturunkan dari keseimbangan statis robot di anak tangga (Wardana dkk., 2019).

Dengan pengendali tersebut robot sudah dapat menaiki anak tangga, tetapi membutuhkan ruang yang cukup luas untuk memulihkan kestabilan setelah naik sehingga dapat jatuh pada tangga bertapak sempit. Untuk mengatasinya, ditambahkan torsi tambahan (*supplementary torque*) bernilai konstan Ks yang diaktifkan ketika sudut lengan mencapai ambang atas φt dan dinonaktifkan ketika sudut lengan kembali ke ambang bawah φb (Wardana dkk., 2019). Waktu pemberian torsi ini krusial, bila diberikan segera setelah roda menyentuh anak tangga, badan miring ke belakang dan robot tidak dapat naik (Wardana dkk., 2019). Skema yang sama, yaitu umpan balik linear ditambah torsi tambahan berbasis ambang sudut lengan, kemudian dipakai pada robot pendulum beroda satu yang dilengkapi *control moment gyroscope* untuk kestabilan lateral, dengan ambang atas −37° dan ambang bawah −10° (Wardana dkk., 2020).

Hasil penelitian terdahulu menunjukkan bahwa pendekatan tersebut efektif. Pada eksperimen dengan replika tangga empat anak tangga (lebar tapak 40 cm, tinggi 12 cm), robot dua roda dengan torsi tambahan berhasil menaiki keempat anak tangga dengan waktu sekitar 1,8 detik per anak tangga, sedangkan tanpa torsi tambahan robot jatuh setelah menaiki dua anak tangga. Torsi tambahan juga menurunkan kemiringan badan maksimum dari 0,17 rad menjadi 0,13 rad (Wardana dkk., 2019). Pada simulasi, torsi tambahan memperpendek jarak pemulihan kestabilan dan memungkinkan robot menaiki tapak yang lebih sempit. Analisis *limit cycle* pada simulasi 25 anak tangga (lebar 40 cm, tinggi 12 cm, Ks = 7,2 Nm) menghasilkan nilai mutlak seluruh nilai eigen di bawah satu sehingga siklus pendakian dinilai stabil, sedangkan tanpa torsi tambahan dua nilai eigen melebihi satu (Wardana dkk., 2019). Robot beroda satu mampu menaiki empat anak tangga setinggi 12–13 cm dan bertapak 39 cm dengan laju sekitar 2–3 detik per anak tangga, dengan sudut lengan maksimum sekitar 46° dan kemiringan badan sekitar 12° pada setiap pendakian (Wardana dkk., 2020).

Meskipun demikian, terdapat keterbatasan yang menjadi titik tolak penelitian ini. Kedua robot membaca sudut kemiringan badan dan sudut lengan sebagai umpan balik, tetapi komponen torsi tambahannya bernilai konstan dan hanya dihidupkan atau dimatikan oleh ambang sudut lengan, sedangkan bagian torsi yang mengikuti perubahan keadaan robot hanyalah suku umpan balik linear dengan gain tetap. Nilai Ks dan kedua ambang sudut ditentukan secara heuristik karena model dinamik robot saat mendaki belum diturunkan (Wardana dkk., 2019), dan seluruh gain pengendali robot beroda satu ditentukan secara *trial and error* (Wardana dkk., 2020). Hubungan antara Ks dan jarak pemulihan kestabilan pada simulasi pun tidak sepenuhnya monoton: jarak pemulihan cenderung menurun seiring kenaikan Ks, tetapi pada beberapa nilai Ks hasilnya menyimpang dari kecenderungan tersebut (Wardana dkk., 2019). Wardana dkk. (2020) sendiri merencanakan penentuan gain secara analitis pada penelitian lanjutan.

Sebagai alternatif pembangkit torsi, penelitian ini menggunakan pembelajaran penguatan mendalam (*deep reinforcement learning*, DRL) dengan algoritma *Proximal Policy Optimization* (PPO), yaitu metode *policy gradient* yang dapat bekerja pada ruang aksi kontinu seperti torsi (Schulman dkk., 2017); uraian teorinya dibahas pada Bab II. PPO relevan karena kebijakannya dipelajari dari interaksi dengan lingkungan, bukan dari model dinamik pendakian yang diturunkan secara analitis, yakni model yang belum tersedia pada penelitian terdahulu. Pada tugas sejenis, Chamorro dkk. (2024) melatih kebijakan PPO dengan struktur *asymmetric actor-critic* yang memungkinkan robot penyeimbang roda-kaki Ascento menaiki anak tangga setinggi 15 cm di dunia nyata, dan pembelajaran penguatan juga termasuk strategi kendali yang dikaji untuk robot penyeimbang beroda dua (Zhang & Mohamad Nor, 2025). Dalam penelitian ini PPO diposisikan sebagai pengganti pembangkit torsi pada pengendali terdahulu, bukan sebagai klaim bahwa PPO lebih baik atau lebih buruk. Kedua pendekatan memiliki asumsi dan biaya yang berbeda: pengendali terdahulu bergantung pada model terlinearisasi dan penalaan parameter, sedangkan PPO bergantung pada rancangan *reward*, lingkungan simulasi, dan proses pelatihan, serta menghadapi kesenjangan simulasi ke dunia nyata seperti dinamika ban, kontak dengan tepi anak tangga, dan tundaan kendali yang tidak terpodel sempurna (Chamorro dkk., 2024).

Dari uraian tersebut, terdapat beberapa hal yang belum terjawab. Pertama, penelitian terdahulu menunjukkan bahwa besar dan waktu pemberian torsi tambahan menentukan keberhasilan pendakian dan pemulihan kestabilan, tetapi torsi tersebut ditetapkan konstan dan ditala secara heuristik (Wardana dkk., 2019, 2020), sehingga belum diketahui bagaimana kinerja agen yang menyesuaikan torsi secara kontinu berdasarkan kemiringan badan dan perubahan sudut ayunan lengan pada platform yang sama. Kedua, penerapan PPO untuk pendakian tangga yang ditemukan menyasar robot berkaki dan roda-kaki dengan keluaran kebijakan berupa target posisi sendi yang dieksekusi pengendali PD tingkat rendah serta target kecepatan sudut roda (Chamorro dkk., 2024), sedangkan pendekatan pembelajaran pada robot roda-kaki lain mengandalkan gerak angkat kaki yang dipicu kontak roda dengan rintangan (Li dkk., 2025). Hal ini berbeda dengan robot pendulum berlengan ayun yang menggerakkan roda dan lengan dengan satu aktuator melalui mekanisme diferensial (Wardana dkk., 2019), dan sejauh penelusuran penulis belum ditemukan penelitian yang menguji PPO sebagai pembangkit torsi pada robot jenis ini untuk misi pendakian anak tangga. Ketiga, belum diketahui seberapa konsisten agen PPO menjaga keseimbangan sebelum pendakian, melewati anak tangga, dan memulihkan keseimbangan setelahnya, serta bagaimana hubungan antara sudut kemiringan badan, sudut ayunan lengan, dan torsi yang dikeluarkannya.

Penelitian ini layak dilakukan karena bukti empiris tentang kemampuan, keterbatasan, dan konsistensi kinerja PPO pada robot pendulum berlengan ayun dibutuhkan peneliti lain untuk menimbang apakah pendekatan berbasis pembelajaran layak dipertimbangkan pada platform sejenis. Seo dkk. (2023) mengusulkan kriteria untuk menilai kemampuan pendakian tangga robot layanan dalam ruangan; sejalan dengan itu, penelitian ini melaporkan kinerja secara terukur melalui tingkat keberhasilan pendakian dan jumlah anak tangga yang berhasil dinaiki dalam satu sesi pengujian. Kontribusi yang diharapkan adalah (1) gambaran implementasi sistem kendali PPO untuk misi pendakian pada robot *inverted pendulum* berlengan ayun; (2) bukti empiris kinerja PPO, termasuk kegagalan dan keterbatasannya; (3) analisis hubungan sudut kemiringan badan, sudut ayunan lengan, dan keluaran torsi agen; dan (4) penjelasan mekanisme pembacaan sudut dan transmisi torsi yang mendukung analisis tersebut. Penelitian ini tidak menjanjikan bahwa PPO akan lebih unggul daripada metode terdahulu dan tidak dimaksudkan untuk membuktikan metode atau algoritma mana yang lebih baik.

Berdasarkan uraian tersebut, penelitian ini mengimplementasikan sistem kendali berbasis PPO pada robot *inverted pendulum* beroda dua dengan lengan ayun untuk menjalankan misi pendakian anak tangga. Fokus penelitian adalah menilai kinerja PPO dalam tiga hal yaitu, menjaga keseimbangan robot sebelum pendakian, melakukan pendakian dengan menyesuaikan torsi tambahan berdasarkan perubahan sudut kemiringan badan dan sudut ayunan lengan, serta memulihkan keseimbangan setelah pendakian. Kinerja dinilai dari tingkat keberhasilan pendakian dan jumlah anak tangga yang berhasil dinaiki dalam satu sesi pengujian. Selain itu, penelitian ini menganalisis hubungan antara informasi sudut dan keluaran torsi agen, serta mekanisme pembacaan sudut dan transmisi torsi pada robot berdasarkan prinsip mekanika yang relevan. Hasilnya dimaknai sebagai gambaran kinerja PPO pada robot ini, bukan sebagai perbandingan peringkat terhadap metode kendali lain.

## 1.2 Rumusan Masalah

a.  Bagaimana mengimplementasikan sistem kendali berbasis *Proximal Policy Optimization* (PPO) untuk menjalankan tugas pendakian tangga pada robot *inverted pendulum*?

b.  Bagaimana performa agen PPO dalam menjalankan tugas pendakian tangga berdasarkan tingkat keberhasilan pendakian dan jumlah anak tangga yang berhasil dinaiki dalam satu sesi pengujian?

c.  Bagaimana kemampuan agen PPO dalam mempertahankan keseimbangan robot sebelum pendakian dan memulihkan keseimbangan setelah pendakian?

d.  Bagaimana agen PPO menentukan keluaran torsi berdasarkan informasi sudut kemiringan bodi dan sudut ayunan *arm* robot selama proses pendakian tangga?

e.  Bagaimana mekanisme pembacaan sudut dan transmisi torsi pada robot mendukung pelaksanaan tugas pendakian tangga berdasarkan prinsip mekanika yang relevan?

## 1.3 Tujuan Penelitian

a.  Mengimplementasikan sistem kendali berbasis PPO untuk menjalankan tugas pendakian tangga pada robot *inverted pendulum*.

b.  Mengevaluasi performa agen PPO dalam menjalankan tugas pendakian tangga berdasarkan tingkat keberhasilan pendakian dan jumlah anak tangga yang berhasil dinaiki dalam satu sesi pengujian.

c.  Menganalisis kemampuan agen PPO dalam mempertahankan keseimbangan robot sebelum pendakian dan memulihkan keseimbangan setelah pendakian.

d.  Menganalisis hubungan antara informasi sudut kemiringan bodi, sudut ayunan *arm*, dan keluaran torsi agen PPO selama proses pendakian tangga.

e.  Menganalisis mekanisme pembacaan sudut dan transmisi torsi pada robot berdasarkan prinsip mekanika yang relevan sebagai pendukung analisis sistem kendali.

## 1.4 Manfaat Penelitian

a.  Bagi peneliti: memberikan pengalaman dan pemahaman dalam menerapkan PPO untuk kendali torsi adaptif pada robot *inverted pendulum*, termasuk memahami proses pelatihan, evaluasi, dan keterbatasan metode.

b.  Bagi peneliti selanjutnya: menyediakan hasil eksperimen dan dokumentasi yang dapat dijadikan referensi untuk mengembangkan atau mengevaluasi penerapan DRL pada robot dengan karakteristik serupa.

c.  Bagi pembaca: memberikan pemahaman mengenai penerapan PPO untuk pendakian tangga, termasuk kemampuan, keterbatasan, dan hasil pengujian yang diperoleh.

d.  Bagi akademisi: menambah bahan kajian empiris mengenai penerapan DRL pada sistem robotika, khususnya dalam evaluasi kendali, kestabilan robot, dan perpindahan dari simulasi ke sistem fisik jika berhasil dilakukan.

## 1.5 Batasan Masalah

a.  Algoritma PPO difokuskan pada kendali torsi untuk pendakian tangga serta pemeliharaan keseimbangan robot sebelum dan setelah pendakian.

b.  Struktur dan mekanisme robot mengacu pada penelitian terdahulu, tetapi terdapat perbedaan material, massa, desain pada *base* serta *arm* dan karakteristik aktuator sehingga pusat massa dan inersia akan berbeda.

c.  Pelatihan dan evaluasi agen PPO dilakukan menggunakan *physics engine* MuJoCo. Implementasi evaluasi menggunakan bahasa pemrograman C/C++ untuk menyesuaikan dengan lingkungan pengembangan sistem kendali pada robot asli.

d.  Evaluasi mencakup kemampuan menjaga keseimbangan, keberhasilan menaiki anak tangga, dan kestabilan robot setelah pendakian.

e.  Perbedaan parameter robot, dimensi dan kondisi tangga, serta metode pengujian dipertimbangkan dalam interpretasi hasil.

# BAB II TINJAUAN PUSTAKA

## 2.1 Penelitian Terdahulu

**Tabel 2.1 Penelitian terdahulu**

| No. | Penulis (Tahun) | Judul | Metode | Hasil | Relevansi |
|---|---|---|---|---|---|
| 1 | Takaki, Aoyama, dan Ishii (2013) | Development of Inverted Pendulum Robot Capable of Climbing Stairs Using Planetary Wheel Mechanism | *Planetary wheel mechanism* yang menghubungkan roda dan *arm* menggunakan *belt* dan *pulley* dengan satu aktuator | Robot berhasil menaiki tangga setinggi 120–130 mm dengan waktu sekitar 2,4 detik per anak tangga | Menjadi referensi mekanisme *differential*, pergerakan *arm*, perpindahan *center of gravity*, dan mekanisme pendakian robot *inverted pendulum* |
| 2 | Wardana, Takaki, Aoyama, dan Ishii (2019) | Dynamic Modeling and Step-Climbing Analysis of a Two Wheeled Stair Climbing Inverted Pendulum Robot | *State-feedback controller*, *feed-forward constant*, *supplementary torque*, dan analisis *orbital stability* | Tanpa *supplementary torque* robot menaiki dua anak tangga sebelum jatuh, sedangkan dengan *supplementary torque* berhasil menaiki empat anak tangga. | Menjadi referensi utama mengenai pengendalian torsi, kestabilan, dan mekanisme pendakian pada robot *inverted pendulum* dua roda |
| 3 | Wardana, Takaki, Jiang, dan Ishii (2020) | Development of a Single Wheeled Inverted Pendulum Robot Capable of Climbing Stairs | *Differential mechanism* menggunakan *parallel arm*, *belt*, *harmonic drive* dan *pulley* serta CMG untuk kestabilan lateral | Robot berhasil menaiki tangga setinggi 12–13 cm dengan kedalaman pijakan 39 cm dan waktu 2–3 detik per anak tangga | Menjadi referensi penerapan *differential mechanism* dan pengendalian kestabilan pada robot *inverted pendulum* pendaki tangga |
| 4 | Chamorro dkk. (2024) | Reinforcement Learning for Blind Stairs Climbing with Legged and Wheeled Legged Robots | *Reinforcement learning* dengan *asymmetric actor-critic* untuk mempelajari kemampuan pendakian tangga | Robot Ascento berhasil menaiki tangga setinggi 15 cm dalam pengujian nyata | Menjadi referensi penerapan *reinforcement learning* untuk misi pendakian tangga serta penggunaan struktur *actor-critic* |
| 5 | Zhang dan Mohamad Nor (2025) | Control Strategies for Two Wheeled Self Balancing Robotic Systems: A Comprehensive Review | Kajian literatur berbagai metode kendali, termasuk PID, LQR, MPC, *fuzzy logic*, *neural network*, dan *reinforcement learning*. | Menghasilkan klasifikasi dan analisis berbagai metode kendali berdasarkan karakteristik, kebutuhan komputasi dan ketahanan sistem | Menjadi referensi mengenai metode kendali dan penerapan *reinforcement learning* pada robot penyeimbang beroda dua. |
| 6 | Seo dkk. (2023) | Stair Climbing Robots: A Review on Mechanism, Sensing, and Performance Evaluation | Kajian literatur mengenai mekanisme pendakian, metode penginderaan, dan kriteria evaluasi robot pendaki tangga | Menghasilkan klasifikasi mekanisme serta kriteria evaluasi kemampuan pendakian tangga pada berbagai jenis robot. | Menjadi referensi dalam menentukan parameter evaluasi keberhasilan dan kemampuan pendakian anak tangga oleh robot |

## 2.2 Robot *Inverted Pendulum*

*Inverted pendulum* adalah model benda yang berdiri tegak di atas titik tumpu, sehingga posisi tegaknya secara alami tidak stabil dan sedikit gangguan saja dapat membuatnya jatuh ataupun kehilangan keseimbangan (Chan dkk., 2013). Dalam literatur robotika, model ini dipakai untuk menyederhanakan sistem yang rumit menjadi massa utama di pusat massa (*center of mass*) yang ditopang "batang" atau kaki tanpa massa (*massless*), agar keseimbangan dan geraknya lebih mudah dianalisis (Kajita dkk., 2001). Pada dunia robotika, robot *inverted pendulum* dapat dipahami sebagai sistem yang harus terus mengoreksi posisi pusat massanya agar tidak jatuh. Untuk robot dua roda yang *self-balancing*, prinsipnya adalah roda harus bergerak ke arah kemiringan supaya pusat massa kembali berada di atas sumbu roda (Grasser dkk., 2002). Oleh karena itu, *self-balancing robot* selalu memakai umpan balik sensor dan kontrol *real-time* untuk membaca sudut kemiringan tubuh robot, lalu memberikan koreksi pada arah gerak motor (Chan dkk., 2013; Zhang & Mohamad Nor, 2025). Prinsip yang sama digunakan pada robot dalam penelitian ini, dengan tambahan mekanisme *swing arm* yang dijelaskan pada Subbab 2.2.1.

### 2.2.1 *Swing Arm Self-Balancing Robot*

*Swing arm self-balancing robot* adalah robot pendulum terbalik (*inverted pendulum*) beroda dua. Robot ini harus menjaga badannya tetap tegak, tetapi roda tidak terpasang langsung pada badan. Setiap roda terhubung ke badan melalui lengan ayun (*swing arm*). Salah satu ujung lengan berporos pada badan di titik pivot A (poros 1), sedangkan ujung lainnya membawa poros roda (poros 2), dengan jarak antar poros 168 mm. Motor penggerak ikut terpasang pada lengan. Dengan susunan ini, posisi roda terhadap badan dapat berubah ketika lengan berayun, dan kemampuan inilah yang nantinya dimanfaatkan robot untuk menaiki anak tangga (Takaki dkk., 2013; Wardana dkk., 2019). Model 3D mekanisme *swing arm* beserta komponen penyusunnya ditunjukkan pada Gambar 2.1.

[Gambar 2.1 Model 3D *swing arm* beserta komponen penyusunnya]

Susunan komponen tersebut diperlihatkan lebih rinci dari arah samping pada Gambar 2.2. Dari arah ini, *swing arm* membentuk segitiga kaku yang menghubungkan tiga sumbu, yaitu pivot *arm* A (poros 1) yang terpasang pada badan, sumbu motor M, dan sumbu roda R (poros 2). Jarak A ke R adalah 168 mm, jarak A ke M 169 mm, dan jarak M ke R 142 mm. Pada sumbu A terpasang *pulley* 25T yang tetap terhadap badan, pada sumbu M terdapat *pulley* stator 100T dan *pulley* rotor 30T milik motor, sedangkan pada sumbu R terpasang *pulley* roda 90T. Sudut ayun *arm* dibaca oleh *encoder arm*, dan rentang ayunnya dibatasi oleh *stopper arm*.

[Gambar 2.2 Tampak samping *swing arm* dan jarak antarsumbu A, M, dan R]

Seperti pendulum terbalik pada umumnya, posisi tegak robot tidak stabil dengan sendirinya. Begitu titik berat robot bergeser dari atas poros roda, misalnya karena gangguan dari luar, gaya gravitasi akan membuat robot semakin miring hingga terjatuh. Karena itu, robot membutuhkan umpan balik (*feedback*): sensor IMU terus mengukur sudut dan laju kemiringan badan, lalu pengendali mengatur torsi motor untuk mengoreksi setiap kesalahan sudut (Wardana dkk., 2019). Sesuai prinsip yang telah dijelaskan pada Subbab 2.2, koreksi tersebut dilakukan dengan menggerakkan roda ke arah condongnya badan. Gerakan ini mengembalikan titik kontak roda ke bawah titik berat. Selain itu, sesuai hukum ketiga Newton, torsi yang diberikan motor pada roda menghasilkan torsi reaksi yang sama besar dan berlawanan arah pada stator motor (Hibbeler, 2016a). Pada robot ini, torsi reaksi tersebut diteruskan ke lengan dan badan, sehingga ikut mendorong badan kembali ke posisi tegak.

Setiap sisi robot digerakkan oleh satu motor *direct-drive* DDT M1502E dengan torsi *stall* atau torsi maksimum sebesar 10 N·m dan torsi nominal 2 N·m. Torsi motor diperbesar dengan transmisi sabuk (*belt*) 30T:90T (T = *teeth*) antara sumbu M dan sumbu R pada Gambar 2.2, atau sama dengan rasio 1:3, sehingga torsi maksimum di setiap roda mencapai 3 × 10 = 30 N·m. Torsi yang dibutuhkan untuk mengimbangi momen gravitasi saat badan miring sebesar *θ* dapat didekati dengan (Hibbeler, 2016b):

$$\tau_g = Mgl\ \sin\theta \tag{2.1}$$

$$\tau_m = \frac{\tau_g}{2 \cdot 3} \tag{2.2}$$

*M* adalah massa total robot (19,64 kg), *g* adalah percepatan gravitasi (9,81 m/s²), dan *l* adalah jarak titik berat (CoM) ke poros roda (Subbab 2.2.2). Pembagi 2 berasal dari dua motor, dan pembagi 3 dari rasio transmisi. Pada sudut lengan 0°, *l* ≈ 0,153 m, sehingga untuk kemiringan 1° diperoleh $\tau_g$ ≈ 0,51 N·m dan torsi tiap motor $\tau_m$ ≈ 0,086 N·m. Nilai ini masih jauh di bawah torsi nominal motor.

### 2.2.2 *Center of Mass* dan *Center of Gravity*

Pusat massa (*center of mass*, CoM) adalah suatu titik pada sebuah benda atau sistem benda yang dapat dianggap sebagai tempat seluruh massa benda tersebut terkonsentrasi. Dengan kata lain, pusat massa merupakan titik yang mewakili distribusi massa suatu benda secara keseluruhan. Pusat massa tidak harus berada di tengah bentuk fisik benda, melainkan ditentukan oleh cara massa benda tersebut terdistribusi (Hibbeler, 2016b).

Sementara itu, pusat gravitasi (*center of gravity*, CoG) adalah titik tangkap resultan seluruh gaya gravitasi yang bekerja pada setiap bagian benda. Setiap bagian benda yang bermassa mengalami gaya gravitasi, dan gabungan seluruh gaya tersebut menghasilkan gaya berat total yang seolah-olah bekerja pada satu titik, yaitu pusat gravitasi (Hibbeler, 2016b).

Pada robot ini, pusat gravitasi berimpit dengan pusat massa karena percepatan gravitasi dapat dianggap seragam di seluruh bagian robot (Hibbeler, 2016b). Oleh karena itu, selanjutnya kedua titik tersebut disebut CoM. Secara umum, letak CoM dihitung dengan persamaan berikut (Hibbeler, 2016b):

$$x_G = \frac{\sum_i m_i x_i}{M},\ \ z_G = \frac{\sum_i m_i z_i}{M},\ \ M = \sum_i m_i \tag{2.3}$$

dengan $m_i$ adalah massa komponen ke-*i*, ($x_i$, $z_i$) adalah letak titik berat komponen tersebut, dan $M$ adalah massa total robot.

Berbeda dengan robot *self-balancing* konvensional yang rodanya terpasang langsung pada badan, robot ini tersusun atas tiga benda kaku yang terhubung secara berantai, yaitu roda, *swing arm*, dan badan. Badan berputar terhadap pivot *arm* sebesar sudut kemiringan *θ*, sedangkan *swing arm* berputar terhadap poros roda sebesar *θ* + *φ*, dengan *φ* adalah sudut ayun *arm*. Akibatnya, letak CoM terhadap poros roda tidak hanya ditentukan oleh kemiringan badan, tetapi juga oleh sudut *arm*. Dengan menjumlahkan posisi titik berat setiap kelompok massa yang dibobot dengan massanya, diperoleh persamaan CoM khusus robot ini:

$$x_G(\theta,\varphi) = a_1 \sin\theta + a_2 \cos\theta + b_1 \sin(\theta+\varphi) + b_2 \cos(\theta+\varphi) \tag{2.4}$$

$$z_G(\theta,\varphi) = a_1 \cos\theta - a_2 \sin\theta + b_1 \cos(\theta+\varphi) - b_2 \sin(\theta+\varphi) \tag{2.5}$$

dengan koefisien:

$$a_1 = \frac{m_b p_z}{M},\ \ a_2 = \frac{m_b p_x}{M},\ \ b_1 = \frac{m_b q_z + m_a r_z}{M},\ \ b_2 = \frac{m_b q_x + m_a r_x}{M} \tag{2.6}$$

**Tabel 2.2 Arti simbol pada persamaan (2.4) sampai (2.6)**

| **Simbol**                                                                                                                                                                           | **Arti**                                                           | **Satuan** |
|------------|--------------------------------------------------|-----------|
| $x_G$                                                                                             | Jarak mendatar CoM di depan poros roda                             | m          |
| $z_G$                                                                                               | Tinggi CoM di atas poros roda                                      | m          |
| $\theta$                                                                                            | Kemiringan badan, positif bila condong ke depan (IMU)              | rad        |
| $\varphi$                                                                                               | Sudut ayun *arm* terhadap pose nol (*encoder arm*)                 | rad        |
| $M$                                                                                              | Massa total robot                                                  | kg         |
| $m_b$                                                                                             | Massa kelompok badan                                               | kg         |
| *m<sub>a</sub>*                                                                                                                                                                               | Massa kelompok *arm* (kedua sisi)                                  | kg         |
| ($p_x$, $p_z$)    | Letak titik berat badan terhadap pivot A pada pose nol             | m          |
| ($q_x$, $q_z$)   | Letak pivot A terhadap poros roda pada pose nol                    | m          |
| ($r_x$, $r_z$) | Letak titik berat kelompok *arm* terhadap poros roda pada pose nol | m          |

Massa roda tidak muncul dalam persamaan karena titik beratnya berada tepat di poros roda. Stator, rotor, dan *pulley encoder* memang berputar pada porosnya masing-masing, tetapi titik beratnya terletak pada poros tersebut, sehingga ikut berpindah bersama *arm*. Adapun tinggi CoM dari lantai diperoleh dengan menambahkan jari-jari roda pada *z<sub>G</sub>*:

$$h_G = z_G + R_{\mathrm{roda}},\quad R_{\mathrm{roda}} = 0{,}2545\ \mathrm{m} \tag{2.7}$$

dengan $h_G$ adalah ketinggian CoM diukur dari lantai. Koefisien $a_1$, $a_2$, $b_1$, dan $b_2$ hanya bergantung pada distribusi massa robot sehingga bernilai tetap. Sudut *θ* dan *φ* dapat diukur secara langsung oleh IMU dan *encoder arm*. Dengan demikian, letak CoM dapat dihitung secara *real-time* dan digunakan oleh pengendali.

Hasil perhitungan letak CoM pada pose acuan, yaitu saat badan tegak dan sudut *arm* bernilai 0°, ditunjukkan pada Gambar 2.3 dan Gambar 2.4. Pada kondisi tanpa massa tambahan, yaitu robot dengan baterai 2 kg yang terpasang 850 mm di atas pivot A, CoM robot berada sekitar 400 mm dari lantai. Ketika massa tambahan 3 kg dipasang 1050 mm di atas pivot A, sehingga massa yang ditambahkan pada robot polos menjadi 5 kg (baterai 2 kg dan massa tambahan 3 kg), CoM naik menjadi sekitar 500 mm dari lantai, dengan jarak *l* = 252 mm dari poros roda dan posisi 61 mm di depan poros roda. Kenaikan CoM ini memperbesar momen gravitasi pada persamaan (2.1), sehingga torsi yang dibutuhkan untuk menyeimbangkan robot ikut bertambah, serta memengaruhi momen inersia robot yang dibahas pada Subbab 2.2.3.

[Gambar 2.3 Letak CoM robot tampak samping, tanpa massa tambahan dan dengan massa tambahan 3 kg]

[Gambar 2.4 Letak CoM robot tampak isometrik]

### 2.2.3 Momen Inersia

Momen inersia merupakan istilah inersia yang dikenakan pada gerak rotasi, yaitu besaran yang menunjukkan resistansi suatu benda terhadap perubahan gerak rotasi pada sumbu tertentu (Hibbeler, 2016a). Berbeda dengan massa yang hanya menunjukkan jumlah materi penyusun benda, momen inersia juga dipengaruhi oleh distribusi massa dan jarak setiap bagian massa terhadap sumbu rotasi. Semakin jauh distribusi massa dari sumbu rotasi, semakin besar momen inersia yang dihasilkan (Hibbeler, 2016a). Dengan demikian, dua benda yang memiliki massa sama belum tentu memiliki momen inersia yang sama apabila distribusi massanya berbeda.

Pada model robot ini, momen inersia berperan dalam menentukan respons rotasi badan robot ketika mengalami gangguan maupun ketika menerima torsi dari sistem kendali. Robot dengan momen inersia yang lebih besar membutuhkan torsi yang lebih besar untuk menghasilkan percepatan sudut yang sama dibandingkan robot dengan momen inersia yang lebih kecil. Oleh karena itu, distribusi massa, bentuk struktur, serta posisi komponen mekanis dapat memengaruhi karakteristik dinamika dan respons pengendalian robot.

Selain itu, perubahan komponen yang bergerak, seperti *swing arm*, dapat mengubah distribusi massa dan momen inersia keseluruhan sistem terhadap sumbu rotasi tertentu. Perubahan tersebut dapat memengaruhi respon gerak ketika melakukan pendakian anak tangga maupun mempertahankan keseimbangannya. Dengan demikian, momen inersia menjadi salah satu parameter mekanis yang perlu diperhatikan dalam perancangan dan pengembangan sistem kendali robot *inverted pendulum*.

Persamaan dasar momen inersia dinyatakan sebagai berikut:

$$I = \sum_{i=1}^{n} m_i r_i^2 \tag{2.8}$$

dengan $I$ adalah momen inersia, $m_i$ adalah massa setiap komponen, $r_i$ adalah jarak tegak lurus komponen terhadap sumbu rotasi, dan *n* adalah jumlah komponen pada robot. Persamaan tersebut menunjukkan bahwa momen inersia tidak hanya ditentukan oleh besarnya massa, tetapi juga oleh posisi distribusi massa terhadap sumbu rotasi.

Pada robot ini, momen inersia yang ditinjau adalah momen inersia terhadap sumbu *pitch* yang melalui poros roda, karena robot jatuh dan diseimbangkan dengan berputar terhadap sumbu tersebut. Karena setiap komponen tidak terletak tepat pada sumbu rotasi, momen inersianya dihitung dengan teorema sumbu sejajar:

$$I_O = \sum_i \left(I_{Gi} + m_i \cdot d_i^2\right) \tag{2.9}$$

dengan $I_{Gi}$ adalah momen inersia komponen ke-*i* terhadap titik beratnya sendiri dan $d_i^2$ adalah kuadrat jarak titik berat komponen tersebut ke poros roda. Hubungan antara momen inersia, torsi, dan percepatan sudut dinyatakan oleh hukum Newton untuk gerak rotasi (Hibbeler, 2016a). Untuk robot sebagai *inverted pendulum* pada kemiringan $\theta$ kecil, persamaannya menjadi (Chan dkk., 2013):

$$I_O \cdot \ddot{\theta} = M \cdot g \cdot l \cdot \theta - \tau \tag{2.10}$$

Suku $M \cdot g \cdot l \cdot \theta$ adalah momen gravitasi yang membuat robot jatuh, sedangkan $\tau$ adalah torsi koreksi dari motor. Karena posisi badan terhadap poros roda bergantung pada sudut *arm* $\varphi$, nilai $I_O$ pada robot ini tidak tetap. Pada massa tambahan 3 kg di 1,05 m, $I_O$ bernilai 4,86 kg·m² saat $\varphi = 0^\circ$ dan naik menjadi 8,67 kg·m² saat *arm* berada di batas −110° ketika memanjat. Dengan demikian, perubahan sudut *swing arm* secara langsung mengubah respons rotasi badan robot, dan pengendali harus mampu bekerja pada rentang momen inersia tersebut. Hubungan antara massa, titik berat, momen inersia, gaya, dan torsi pada robot dirangkum dalam model bidang pada Gambar 2.5 dan Gambar 2.6.

[Gambar 2.5 Model bidang robot: titik berat, gaya, dan kemiringan badan]

Gambar 2.5 menunjukkan model bidang robot yang terdiri atas tiga kelompok massa. Kelompok badan bermassa *m*<sub>1</sub> = 6,56 kg (termasuk baterai 2 kg), dengan titik berat *P*<sub>1</sub> sejauh *l*<sub>1</sub> = 598 mm di atas pivot *arm* A dan momen inersia *I*<sub>1</sub> = 1,005 kg·m<sup>2</sup>. Kelompok *arm*, yang mencakup kedua sisi dan termasuk motor, bermassa *m*<sub>2</sub> = 6,08 kg, dengan titik berat *P*<sub>2</sub> sejauh *l*<sub>2</sub> = 142 mm dari A dan momen inersia *I*<sub>2</sub> = 0,035 kg·m<sup>2</sup>. Kelompok roda bermassa *m*<sub>3</sub> = 7,00 kg, dengan titik berat tepat di poros roda R, jari-jari *R<sub>w</sub>* = 254,5 mm, dan momen inersia *I*<sub>3</sub> = 0,288 kg·m<sup>2</sup>. Bila massa tambahan *m<sub>e</sub>* = 3 kg dipasang pada ketinggian *h<sub>e</sub>* = 1050 mm di atas A, massa kelompok badan menjadi 9,56 kg, titik beratnya naik ke *P*<sub>1</sub>′ sejauh 740 mm, dan momen inersianya menjadi 1,429 kg·m<sup>2</sup>.

*Arm* berbentuk segitiga kaku yang menghubungkan pivot A, poros motor M, dan poros roda R (Gambar 2.6), dengan jarak antarsumbu seperti yang telah ditunjukkan pada Gambar 2.2. Torsi motor *τ<sub>m</sub>* diteruskan ke roda melalui *pulley* 30T:90T (*N*<sub>2</sub> = 3), sehingga torsi roda *τ<sub>w</sub>* = 3*τ<sub>m</sub>*. Stator motor terhubung ke badan melalui *pulley* 100T:25T (*N*<sub>1</sub> = 4), sehingga badan menerima torsi reaksi *τ<sub>b</sub>* = −*τ<sub>m</sub>*/*N*<sub>1</sub> = −0,25*τ<sub>m</sub>* dan *arm* menerima *τ<sub>a</sub>* = −(*N*<sub>2</sub> − 1/*N*<sub>1</sub>)*τ<sub>m</sub>* = −2,75*τ<sub>m</sub>*. Akibat hubungan ini, stator ikut berputar sebesar *θ*<sub>stator</sub> = −$\varphi/N_1$ ketika *arm* berayun.

[Gambar 2.6 Model bidang *swing arm*: transmisi, torsi, dan sudut *arm*]

Gaya yang bekerja pada robot adalah gaya berat setiap kelompok massa serta gaya normal *N* dan gaya gesek *F* pada titik kontak roda dengan lantai, dengan syarat *F* ≤ $\mu$*N* agar roda tidak tergelincir (Hibbeler, 2016b). Momen inersia seluruh robot terhadap poros roda, *I<sub>O</sub>*, merupakan jumlah momen inersia setiap kelompok terhadap titik beratnya ditambah *m<sub>i</sub>*·*d<sub>i</sub>*<sup>2</sup>, dengan *d<sub>i</sub>* adalah jarak titik berat kelompok ke poros roda, sesuai persamaan (2.9).

### 2.2.4 *Floating Stator Differential Mechanism*

*Differential mechanism* merupakan mekanisme transmisi yang memungkinkan gerakan atau torsi dari satu atau beberapa sumber daya didistribusikan ke beberapa *output* (Uicker dkk., 2017). Mekanisme diferensial juga memungkinkan perbedaan kecepatan rotasi antara bagian-bagian *output*-nya (Uicker dkk., 2017). Sementara itu, *floating stator* mengacu pada konfigurasi motor listrik yang bagian statornya tidak sepenuhnya dikunci pada rangka sehingga dapat bergerak atau berotasi secara mekanis. Gerakan stator tersebut dapat dimanfaatkan sebagai bagian dari transmisi, seperti yang diterapkan pada robot *inverted pendulum* dalam penelitian ini.

Susunan mekanisme tersebut pada robot ini ditunjukkan pada Gambar 2.7, yaitu potongan model tiga dimensi *swing arm* kanan pada bidang yang melewati sumbu pivot A dan sumbu motor M. Poros pivot A dan *pulley* 25T terpasang tetap pada badan, sedangkan *swing arm* berputar terhadap poros tersebut melalui *bearing*. Motor DDT M1502E dipasang pada sumbu M di dalam *swing arm*. Stator motor tidak dibaut mati, tetapi terpasang pada poros stator yang ditopang *bearing* pada *swing arm* sehingga stator dapat ikut berputar. *Pulley* 100T yang menyatu dengan stator dihubungkan dengan sabuk ke *pulley* 25T pada badan. Di sisi lain, rotor motor terhubung melalui piringan penghubung ke *pulley* 30T yang ditopang *bearing* pada penahan *pulley*, kemudian menggerakkan *pulley* 90T dan hub roda melalui sabuk.

[Gambar 2.7 Potongan tiga dimensi *floating stator differential* pada *swing arm* kanan]

Agar hubungan antarkomponen lebih mudah diamati, susunan yang sama digambarkan dalam bentuk sketsa potongan dua dimensi pada Gambar 2.8. Pada sketsa ini, sumbu A, M, dan R digambarkan berjajar sesuai jaraknya di sepanjang *swing arm*, yaitu 168 mm antara A dan M serta 142 mm antara M dan R. Bagian yang berputar bersama stator diberi arsir miring ke kanan, sedangkan bagian rotor dan roda diberi arsir miring ke kiri. Dari sketsa tersebut terlihat bahwa terdapat dua jalur transmisi yang berasal dari satu motor. Jalur stator berakhir pada *pulley* 25T yang terpasang tetap pada badan, sedangkan jalur rotor berakhir pada roda.

[Gambar 2.8 Sketsa potongan mekanisme *floating stator differential* (skematis, sumbu A, M, dan R dibentangkan)]

Torsi yang dihasilkan motor bekerja sama besar dan berlawanan arah pada rotor dan stator. Rotor menyalurkan torsi ke roda melalui *pulley* 30T dan 90T, sedangkan stator menyalurkan torsi reaksinya ke *swing arm* melalui *pulley* 100T yang terhubung dengan *pulley* 25T pada badan. Besar torsi yang diterima roda, *swing arm*, dan badan mengikuti rasio *pulley* yang telah diuraikan pada Subbab 2.2.3, dengan torsi pada *swing arm* dan badan berlawanan arah terhadap torsi pada roda. Jumlah ketiganya sama dengan nol karena seluruhnya merupakan gaya dalam yang berasal dari satu motor.

Ke mana gerakan tersalurkan ditentukan oleh jalur yang hambatannya lebih kecil, sebagaimana diilustrasikan pada Gambar 2.9. Saat robot tidak sedang menaiki anak tangga (Gambar 2.9(a)), roda dapat menggelinding dengan mudah, sedangkan *swing arm* tertahan oleh berat robot yang ditopangnya, sehingga torsi motor akan menghasilkan putaran roda (Takaki dkk., 2013). Namun, ketika robot menaiki anak tangga, roda tertahan oleh anak tangga sehingga rotor tidak dapat berputar bebas (Gambar 2.9(b)). Akibatnya, torsi reaksi motor disalurkan melalui stator ke *swing arm* sehingga *arm* berayun mengelilingi poros roda hingga bersandar pada *stopper* dan badan robot condong ke arah anak tangga (Takaki dkk., 2013; Wardana dkk., 2019). Pada konfigurasi massa tambahan 3 kg di ketinggian 1050 mm dengan *stopper* −110°, kemiringan badan yang dibutuhkan sekitar 25°. Setelah titik berat robot cukup maju, torsi motor diperbesar sehingga roda naik ke atas anak tangga (Gambar 2.9(c)). Dengan mekanisme ini, satu motor pada setiap sisi dapat menggerakkan roda sekaligus mengayunkan *swing arm* tanpa memerlukan motor tambahan (Takaki dkk., 2013; Wardana dkk., 2020).

[Gambar 2.9 Kondisi torsi pada *swing arm*: (a) berjalan di lantai datar, (b) roda tertahan anak tangga, (c) roda naik ke anak tangga]

## 2.3 *Reinforcement Learning*

*Reinforcement learning* (RL) merupakan salah satu pendekatan dalam *machine learning* yang memungkinkan suatu agen (*agent*) mempelajari cara mengambil keputusan melalui interaksi dengan lingkungan (*environment*) (Sutton & Barto, 2018). Proses pembelajaran dilakukan berdasarkan pengalaman yang diperoleh agen ketika melakukan suatu tindakan dan menerima umpan balik berupa nilai penghargaan (*reward*) atau penalti (*penalty*) dari lingkungan. Berbeda dengan metode *supervised learning* yang menggunakan data berlabel sebagai acuan, *reinforcement learning* tidak memerlukan contoh tindakan yang benar untuk setiap kondisi (Sutton & Barto, 2018). Agen harus mempelajari tindakan yang tepat melalui proses percobaan dan evaluasi terhadap hasil tindakan yang telah dilakukan. Tujuan utama dari pendekatan ini adalah memperoleh kebijakan (*policy*) yang mampu memaksimalkan akumulasi *reward* selama proses interaksi dengan lingkungan (Sutton & Barto, 2018).

Dalam *reinforcement learning*, terdapat beberapa komponen utama yang saling berhubungan, yaitu *agent*, *environment*, *state*, *action*, *reward*, dan *policy*. Agen merupakan entitas yang melakukan proses pembelajaran dan menentukan tindakan, sedangkan *environment* merupakan lingkungan tempat agen berinteraksi. *State* menggambarkan kondisi lingkungan yang diamati oleh agen pada suatu waktu, sementara *action* merupakan tindakan yang dipilih agen berdasarkan kondisi tersebut. Setelah tindakan dilakukan, lingkungan memberikan *reward* sebagai umpan balik terhadap hasil tindakan dan menghasilkan kondisi berikutnya. Adapun *policy* merupakan aturan atau strategi yang digunakan agen untuk menentukan tindakan berdasarkan kondisi yang diamati. Proses tersebut berlangsung secara berulang pada setiap langkah waktu: agen mengamati *state*, memilih *action*, menerima *reward*, lalu mengamati *state* berikutnya (Sutton & Barto, 2018).

Pada penelitian ini, agen berupa pengendali robot, *environment* berupa simulasi robot beserta lantai dan anak tangga, *state* berupa kondisi robot seperti kemiringan badan, kecepatan, dan sudut *arm*, sedangkan *action* berupa perintah torsi motor. Penerapan komponen-komponen tersebut pada pelatihan robot *inverted pendulum* dalam penelitian ini dirangkum pada Tabel 2.3.

**Tabel 2.3 Komponen *reinforcement learning* pada penelitian ini**

| **Komponen RL**             | **Penerapan pada penelitian**                                                                                                                                                     |
|----------------------|--------------------------------------------------|
| *Agent*                     | *Policy* PPO                                                                                                                                                                      |
| *Environment*               | Simulasi MuJoCo: robot, lantai, tanjakan, dan anak tangga                                                                                                                         |
| *State*                     | 19 masukan: IMU, *encoder arm*, *encoder* motor, aksi sebelumnya, perintah kecepatan maju dan belok, galat arah hadap, saklar mode memanjat, serta posisi CoM terhadap poros roda |
| *Action*                    | 2 nilai kontinu −1 sampai 1 yang dikalikan 10 N·m menjadi torsi motor kanan dan kiri                                                                                              |
| *Reward*                    | Hadiah untuk badan tegak serta mengikuti kecepatan dan arah perintah; penalti untuk goyangan badan, torsi berlebih, perubahan aksi yang kasar, badan menyentuh lantai, dan jatuh  |
| Langkah waktu (*time step*) | Satu keputusan setiap 0,02 s (50 Hz)                                                                                                                                              |

Tabel 2.3 menunjukkan bahwa *state* robot terdiri atas 19 besaran kontinu dan *action*-nya berupa dua nilai torsi yang juga kontinu. Pada *reinforcement learning* klasik, nilai setiap pasangan kondisi dan tindakan umumnya disimpan dalam bentuk tabel (Sutton & Barto, 2018). Cara ini hanya efektif apabila jumlah kondisi dan tindakan terbatas, sehingga untuk sistem dengan kondisi yang kontinu dan beragam, seperti robot pada penelitian ini, diperlukan pendekatan lain yang dibahas pada sub-bab berikutnya.

### 2.3.1 *Deep Reinforcement Learning*

*Deep reinforcement learning* (DRL) merupakan pengembangan dari *reinforcement learning* yang menggabungkan prinsip pembelajaran berbasis interaksi dengan kemampuan *deep learning*, khususnya penggunaan jaringan saraf tiruan (*deep neural network*) (Arulkumaran dkk., 2017). Penggunaan jaringan saraf tiruan memungkinkan agen mempelajari hubungan yang kompleks antara kondisi dalam lingkungan, tindakan, dan hasil yang diperoleh tanpa harus menyimpan seluruh kemungkinan kondisi dalam bentuk tabel. Jaringan saraf tiruan digunakan sebagai pendekatan untuk merepresentasikan dan memperkirakan fungsi kebijakan (*policy function*) maupun fungsi nilai (*value function*) berdasarkan data yang diperoleh selama proses pembelajaran. Dengan demikian, DRL memungkinkan penerapan *reinforcement learning* pada masalah yang memiliki ruang kondisi dan tindakan yang kompleks serta berdimensi tinggi (Arulkumaran dkk., 2017; Mnih dkk., 2015).

Pada penerapannya, jaringan saraf tiruan menerima informasi kondisi lingkungan sebagai masukan (*input*), kemudian melakukan pemrosesan untuk menghasilkan keluaran (*output*) yang digunakan dalam proses pengambilan keputusan. Selama proses pelatihan, parameter jaringan diperbarui berdasarkan pengalaman interaksi agen dengan lingkungan serta nilai penghargaan yang diperoleh. Pembaruan tersebut dilakukan secara berulang agar jaringan dapat menghasilkan keputusan yang semakin sesuai dengan tujuan pembelajaran.

Kemampuan tersebut dibutuhkan oleh robot pada penelitian ini. Robot *swing arm* tersebut merupakan sistem yang tidak stabil secara alami. Badan robot harus terus dijaga agar tidak jatuh, sementara roda, *swing arm*, dan motor saling terhubung melalui transmisi *pulley* sehingga satu perintah torsi memengaruhi beberapa bagian sekaligus. Kesulitan ini bertambah ketika robot menaiki anak tangga. Titik kontak roda berpindah dari lantai ke tepi anak tangga, sudut *arm* berubah besar, dan titik berat robot bergeser terhadap poros roda. Perilaku tersebut bersifat nonlinier dan melibatkan kontak yang berubah-ubah sehingga sulit dirumuskan dalam satu model matematis yang cukup sederhana untuk dirancang pengendalinya secara manual.

*Reinforcement learning* memungkinkan *controller* belajar langsung dari interaksi dengan lingkungan simulasi tanpa harus merumuskan model dinamika robot secara lengkap (Chamorro dkk., 2024; Hwangbo dkk., 2019). Namun, sebagaimana ditunjukkan pada Tabel 2.3, kondisi dan aksi robot ini bersifat kontinu sehingga pendekatan berbasis tabel tidak dapat digunakan. Oleh sebab itu, digunakan *deep reinforcement learning* yang dapat memanfaatkan jaringan saraf tiruan untuk memetakan 19 masukan sensor menjadi perintah torsi motor secara langsung. Jaringan saraf juga mampu menggeneralisasi sehingga kondisi yang belum pernah ditemui secara persis selama pelatihan tetap dapat ditangani berdasarkan kemiripannya dengan kondisi yang pernah dipelajari.

Arsitektur agen DRL yang digunakan pada penelitian ini ditunjukkan pada Gambar 2.10. Lingkungan simulasi MuJoCo memberikan *state* *s*<sub>t</sub> berupa 19 masukan yang dikelompokkan berdasarkan sumbernya, yaitu IMU, *encoder arm*, *encoder* motor, aksi sebelumnya, perintah gerak, galat arah hadap, mode memanjat, dan titik berat. *State* tersebut diteruskan ke dua jaringan saraf yang terpisah dengan struktur yang sama, yaitu dua lapisan tersembunyi berisi 256 dan 128 neuron dengan fungsi aktivasi ELU. Jaringan *actor* *π<sub>θ</sub>*(*a*<sub>t</sub> \| *s*<sub>t</sub>) menghasilkan dua keluaran yang menjadi nilai tengah distribusi Gaussian. Dari distribusi tersebut diambil sampel aksi *a*<sub>t</sub> yang dikalikan 10 N·m menjadi torsi motor kanan dan kiri, kemudian dikirimkan kembali ke lingkungan. Jaringan *critic* *V<sub>ϕ</sub>*(*s*<sub>t</sub>) menghasilkan satu keluaran berupa perkiraan nilai kondisi saat ini. Nilai tersebut bersama *reward* *r*<sub>t</sub> dari lingkungan digunakan untuk memperbarui bobot *θ* pada *actor* dan *ϕ* pada *critic*.

[Gambar 2.10 Arsitektur agen *deep reinforcement learning* pada robot *swing arm*]

Salah satu algoritma DRL yang menerapkan prinsip tersebut, sekaligus yang digunakan pada penelitian ini untuk memperbarui bobot kedua jaringan, adalah *Proximal Policy Optimization*.

### 2.3.2 *Proximal Policy Optimization*

*Proximal Policy Optimization* (PPO) merupakan salah satu algoritma dalam *deep reinforcement learning* yang termasuk dalam kelompok metode *policy gradient* dan menggunakan pendekatan *actor-critic* (Schulman dkk., 2017). PPO dirancang untuk mengoptimalkan kebijakan agen melalui pembaruan parameter secara bertahap dengan membatasi perubahan kebijakan pada setiap iterasi pelatihan. Pembatasan tersebut bertujuan untuk menghindari perubahan kebijakan yang terlalu besar sehingga proses pembelajaran dapat berlangsung lebih stabil. PPO menggunakan mekanisme *clipped surrogate objective* untuk membatasi perubahan probabilitas tindakan antara kebijakan terbaru dan kebijakan sebelumnya (Schulman dkk., 2017).

Dalam penerapannya, PPO menggunakan dua jaringan utama yang disebut *actor* dan *critic*. *Actor* bertugas menghasilkan kebijakan yang menentukan tindakan berdasarkan kondisi lingkungan yang diterima sebagai masukan. Sementara itu, *critic* bertugas memperkirakan nilai suatu kondisi berdasarkan akumulasi penghargaan yang diperkirakan dapat diperoleh agen. Informasi dari kedua jaringan tersebut digunakan dalam proses evaluasi dan pembaruan kebijakan. *Actor* mempelajari tindakan yang perlu ditingkatkan atau dikurangi probabilitasnya, sedangkan *critic* membantu memperkirakan kualitas keputusan yang diambil oleh *actor*. Perkiraan kualitas keputusan inilah yang kemudian digunakan di dalam fungsi objektif PPO.

Salah satu mekanisme utama PPO adalah *clipped surrogate objective* yang digunakan untuk mengendalikan besarnya perubahan kebijakan. Secara matematis, fungsi objektif tersebut dirumuskan sebagai berikut (Schulman dkk., 2017):

$$L^{\mathrm{CLIP}}(\theta) = \hat{E}_t\left[\min\left(r_t(\theta)\hat{A}_t,\ \mathrm{clip}\left(r_t(\theta), 1-\varepsilon, 1+\varepsilon\right)\hat{A}_t\right)\right] \tag{2.11}$$

Dari persamaan di atas, *θ* merupakan parameter kebijakan baru, *r*<sub>t</sub>(*θ*) merupakan rasio probabilitas tindakan antara kebijakan terbaru dan kebijakan sebelumnya, *Â*<sub>t</sub> merupakan estimasi *advantage* yang menilai apakah suatu tindakan memberikan hasil lebih baik atau lebih buruk dibandingkan perkiraan nilai pada kondisi saat ini, *ε* merupakan parameter pembatas (*clipping parameter*), dan *Ê*<sub>t</sub> adalah nilai rata-rata berdasarkan sampel pengalaman yang diperoleh. Rasio probabilitas *r*<sub>t</sub>(*θ*) dihitung dengan persamaan berikut (Schulman dkk., 2017):

$$r_t(\theta) = \frac{\pi_\theta(a_t \mid s_t)}{\pi_{\theta_{\mathrm{old}}}(a_t \mid s_t)} \tag{2.12}$$

dengan *π<sub>θ</sub>*(*a*<sub>t</sub> \| *s*<sub>t</sub>) adalah probabilitas kebijakan baru memilih tindakan *a*<sub>t</sub> pada kondisi *s*<sub>t</sub>, sedangkan *π<sub>θold</sub>*(*a*<sub>t</sub> \| *s*<sub>t</sub>) adalah probabilitas yang sama pada kebijakan sebelum diperbarui. Nilai *r*<sub>t</sub>(*θ*) yang lebih besar dari 1 berarti tindakan tersebut menjadi lebih mungkin dipilih oleh kebijakan baru, dan sebaliknya.

Mekanisme *clipping* membatasi rasio perubahan probabilitas tindakan agar tidak memberikan pembaruan kebijakan yang terlalu besar. Rasio tersebut dibatasi pada rentang 1 − *ε* sampai 1 + *ε*, kemudian fungsi min memilih nilai yang lebih kecil di antara hasil tanpa pembatasan dan hasil dengan pembatasan sehingga pembaruan kebijakan tetap bersifat konservatif. Dengan demikian, PPO berupaya menjaga proses optimasi agar tidak mengalami perubahan perilaku secara drastis dalam satu iterasi pelatihan (Schulman dkk., 2017).

Terdapat beberapa algoritma *deep reinforcement learning* yang dapat digunakan untuk melatih *controller* robot. Algoritma berbasis nilai seperti *Deep Q-Network* hanya dapat memilih tindakan dari sekumpulan pilihan diskret sehingga kurang sesuai untuk robot ini yang membutuhkan keluaran torsi motor bernilai kontinu (Mnih dkk., 2015). PPO termasuk metode *policy gradient* yang secara langsung menghasilkan distribusi probabilitas tindakan kontinu, yaitu distribusi Gaussian torsi motor kanan dan kiri, sehingga sesuai dengan kebutuhan aksi pada robot ini.

PPO dipilih karena kestabilan proses pelatihannya. Pada robot *inverted pendulum*, pembaruan kebijakan yang terlalu besar dapat membuat perilaku robot berubah drastis, misalnya dari mampu berdiri menjadi langsung jatuh, sehingga hasil pelatihan sebelumnya hilang. Mekanisme *clipped surrogate objective* pada PPO membatasi besarnya perubahan kebijakan pada setiap iterasi sehingga peningkatan kemampuan robot berlangsung bertahap dan terkendali. Sifat ini penting karena pelatihan pada robot ini dilakukan secara bertahap melalui kurikulum, dimulai dari menyeimbangkan badan hingga menaiki anak tangga, serta melibatkan pemindahan bobot jaringan. Pada proses tersebut, kebijakan yang sudah dipelajari perlu dipertahankan sambil terus disempurnakan.

Selain itu, PPO bekerja dengan data yang dikumpulkan dari banyak lingkungan sekaligus sehingga sesuai dengan simulasi MuJoCo yang dijalankan pada delapan lingkungan paralel (Schulman dkk., 2017). Algoritma *off-policy* seperti *Soft Actor-Critic* umumnya lebih hemat data, tetapi pada penelitian ini data simulasi dapat dihasilkan dengan cepat dan murah sehingga kestabilan pelatihan lebih diutamakan daripada efisiensi data (Haarnoja dkk., 2018). PPO juga memiliki jumlah *hyperparameter* yang relatif sedikit dan tidak terlalu sensitif terhadap pengaturannya (Schulman dkk., 2017). Algoritma ini telah banyak digunakan untuk melatih *controller* robot berkaki maupun robot beroda di lingkungan simulasi dan telah tersedia dalam pustaka Stable-Baselines3 yang digunakan pada penelitian ini (Chamorro dkk., 2024; Raffin dkk., 2021; Rudin dkk., 2022).

Alur pelatihan PPO pada penelitian ini ditunjukkan pada Gambar 2.11 dan terdiri atas tiga tahap yang berulang. Pada tahap pertama, *actor* dengan kebijakan lama *π<sub>θold</sub>* dijalankan pada delapan lingkungan MuJoCo secara paralel. Setiap lingkungan dijalankan selama 512 langkah sehingga terkumpul 4096 sampel pengalaman yang disimpan dalam *buffer* trayektori, berisi *state*, aksi, *reward*, log probabilitas aksi, dan nilai *V<sub>ϕ</sub>*(*s*<sub>t</sub>). Pada tahap kedua, *advantage* *Â*<sub>t</sub> dihitung menggunakan *Generalized Advantage Estimation* (GAE) dengan faktor diskon *γ* = 0,99 dan parameter *λ* = 0,95, sekaligus target nilai *R̂*<sub>t</sub> untuk *critic*.

Pada tahap ketiga, kedua jaringan dioptimasi selama 6 *epoch* menggunakan *minibatch* berisi 512 sampel dan *optimizer* Adam. *Actor* diperbarui menggunakan fungsi objektif *clipped surrogate* pada persamaan (2.11) dengan *ε* = 0,2, sedangkan *critic* diperbarui dengan meminimalkan galat kuadrat antara *V<sub>ϕ</sub>*(*s*<sub>t</sub>) dan *R̂*<sub>t</sub>. Kedua bagian tersebut digabungkan dalam satu fungsi rugi total yang juga memuat suku entropi untuk menjaga eksplorasi (Schulman dkk., 2017). Laju belajar yang digunakan adalah 3·10<sup>−4</sup> pada Misi 1 dan 2·10<sup>−4</sup> pada Misi 2, dan pembaruan dihentikan lebih awal apabila divergensi KL melebihi 0,03. Setelah tahap ketiga selesai, kebijakan baru menggantikan kebijakan lama (*θ*<sub>old</sub> ← *θ*) dan digunakan untuk mengumpulkan data berikutnya. Siklus ini diulang hingga 4 juta langkah pada Misi 1 dan 20 juta langkah pada Misi 2.

[Gambar 2.11 Alur pelatihan *Proximal Policy Optimization* pada penelitian ini]

Seluruh tahap tersebut tidak diimplementasikan dari awal, tetapi dijalankan menggunakan pustaka yang telah tersedia, sebagaimana dijelaskan pada sub-bab berikutnya.

### 2.3.3 Gymnasium dan Stable-Baselines3

Gymnasium merupakan pustaka Python yang menyediakan antarmuka standar untuk mengembangkan lingkungan (*environment*) dalam penerapan *reinforcement learning* (Towers dkk., 2024). Gymnasium memungkinkan pengembang mendefinisikan lingkungan pembelajaran serta mekanisme interaksi antara agen dan lingkungan melalui beberapa komponen utama, seperti *observation space*, *action space*, serta fungsi reset() dan step(). *Observation space* digunakan untuk menentukan bentuk dan rentang informasi kondisi lingkungan yang dapat diamati oleh agen, sedangkan *action space* digunakan untuk mendefinisikan jenis dan rentang tindakan yang dapat diberikan agen. Fungsi reset() berperan menginisialisasi lingkungan ke kondisi awal satu episode, sementara step() menjalankan satu langkah interaksi berdasarkan tindakan agen dan menghasilkan observasi berikutnya, nilai *reward*, status penghentian episode, serta informasi tambahan mengenai kondisi lingkungan. Dengan adanya antarmuka tersebut, Gymnasium memungkinkan berbagai algoritma *reinforcement learning* terhubung dengan lingkungan menggunakan struktur *input* dan *output* yang seragam (Towers dkk., 2024).

Sementara itu, Stable-Baselines3 merupakan pustaka Python yang menyediakan implementasi berbagai algoritma *reinforcement learning* untuk melatih dan menjalankan pembelajaran. Pustaka ini menyediakan sejumlah algoritma, seperti PPO, A2C, DQN, dan SAC (Raffin dkk., 2021). Stable-Baselines3 dikembangkan menggunakan PyTorch sebagai dasar implementasi jaringan saraf tiruan dan menyediakan berbagai komponen yang diperlukan dalam proses pembelajaran, termasuk pengelolaan data pengalaman, pembaruan parameter jaringan, serta optimalisasi kebijakan agen (Paszke dkk., 2019; Raffin dkk., 2021). Melalui pustaka ini, pengguna dapat menerapkan algoritma pembelajaran tanpa harus membangun seluruh mekanisme algoritma dari awal, cukup dengan menentukan algoritma, konfigurasi jaringan kebijakan, lingkungan pembelajaran, serta parameter pelatihan sesuai kebutuhan. Selain itu, Stable-Baselines3 menyediakan fungsi untuk menjalankan proses pelatihan, menghasilkan tindakan berdasarkan kebijakan yang telah dipelajari, serta menyimpan dan memuat kembali model hasil pelatihan (Raffin dkk., 2021).

Dalam penelitian ini, Gymnasium dan Stable-Baselines3 digunakan secara terintegrasi untuk menghubungkan model robot pada MuJoCo (dibahas pada Subbab 2.4.1) dengan algoritma PPO. Gymnasium berperan sebagai antarmuka lingkungan simulasi yang mengatur pertukaran informasi antara agen dan model robot, seperti menerima kondisi robot berupa sudut kemiringan, kecepatan sudut, dan parameter gerak lainnya sebagai observasi, serta meneruskan tindakan agen berupa perintah kendali ke simulasi. Setelah tindakan dijalankan, lingkungan menghasilkan kondisi berikutnya beserta nilai *reward* sebagai umpan balik terhadap tindakan yang dilakukan. Selanjutnya, Stable-Baselines3 menjalankan algoritma PPO untuk memanfaatkan pengalaman interaksi tersebut dalam memperbarui parameter jaringan *actor* dan *critic* sehingga agen dapat mempelajari kebijakan pengendalian berdasarkan kondisi robot dan hasil tindakan yang diperoleh. Melalui proses interaksi dan pembelajaran yang dilakukan secara berulang, agen diharapkan mampu menghasilkan tindakan kendali yang sesuai untuk mempertahankan keseimbangan dan mendukung pelaksanaan misi pendakian anak tangga. Model hasil pelatihan kemudian dapat disimpan dan digunakan kembali untuk menghasilkan tindakan kendali berdasarkan kondisi robot yang diamati.

## 2.4 *Physics Engine*

*Physics engine* merupakan perangkat lunak yang digunakan untuk menyimulasikan perilaku fisik suatu objek berdasarkan hukum dan prinsip fisika (Collins dkk., 2021). Dalam simulasi robotika, *physics engine* berfungsi untuk memperhitungkan dan memperkirakan bagaimana robot berperilaku ketika berinteraksi dengan lingkungan virtual, seperti ketika bergerak, mengalami tumbukan, menerima gaya, atau berinteraksi dengan permukaan.

Untuk menghasilkan perilaku tersebut, *physics engine* bekerja dengan memperhitungkan berbagai parameter fisik yang dimiliki objek, seperti massa, momen inersia, posisi, kecepatan, percepatan, gaya, dan torsi. Selain itu, *physics engine* juga dapat menyimulasikan interaksi antara objek dengan lingkungan, seperti gravitasi, gesekan, kontak, dan tumbukan. Berdasarkan parameter tersebut, *physics engine* menghitung perubahan kondisi fisik objek dari suatu langkah waktu (*time step*) ke langkah waktu berikutnya sehingga menghasilkan simulasi gerakan yang menyerupai perilaku objek di dunia nyata (Collins dkk., 2021).

Dalam bidang robotika, *physics engine* memungkinkan pengembangan dan pengujian sistem kendali robot tanpa harus selalu menggunakan perangkat keras fisik. Robot dapat direpresentasikan dalam lingkungan virtual dengan menggunakan model tiga dimensi yang dilengkapi parameter mekanis, seperti massa, distribusi massa, momen inersia, serta karakteristik aktuator dan sensor. Selanjutnya, sistem kendali dapat dihubungkan dengan simulasi untuk mengamati respons robot terhadap perintah kendali maupun gangguan dari lingkungan. Hal ini memungkinkan pengembang untuk menguji algoritma, mengevaluasi kestabilan, serta mengamati perilaku robot dalam berbagai kondisi sebelum diterapkan pada robot fisik (Collins dkk., 2021; Erez dkk., 2015). Salah satu *physics engine* yang banyak digunakan untuk keperluan tersebut, sekaligus yang digunakan pada penelitian ini, adalah MuJoCo.

### 2.4.1 *Multi-Joint Dynamics with Contact* (MuJoCo)

MuJoCo merupakan mesin fisika serbaguna yang dirancang untuk memfasilitasi penelitian dan pengembangan di bidang robotika, biomekanik, grafis dan animasi, pembelajaran mesin, serta bidang lain yang membutuhkan simulasi interaksi yang cepat dan akurat antara struktur artikulasi dan lingkungannya (Google DeepMind, t.t.; Todorov dkk., 2012). MuJoCo berupa pustaka C/C++ dengan API C yang ditujukan untuk peneliti dan pengembang. Modul simulasi *runtime*-nya dioptimalkan untuk memaksimalkan kinerja dan beroperasi pada struktur data dasar yang telah dialokasikan sebelumnya oleh *parser* dan *compiler* XML bawaan. Pengguna mendefinisikan model menggunakan bahasa deskripsi asli MuJoCo, yaitu MJCF, yang berupa *file* XML yang dirancang agar mudah dibaca dan diedit oleh manusia (Google DeepMind, t.t.). *File* model URDF juga dapat dimuat. Pustaka ini mencakup visualisasi interaktif dengan GUI asli yang di-*render* menggunakan OpenGL. Selain itu, MuJoCo menyediakan sejumlah besar fungsi utilitas untuk menghitung besaran yang relevan secara fisik (Google DeepMind, t.t.).

Dengan kemampuan tersebut, pada penelitian ini MuJoCo berperan sebagai lingkungan virtual yang digunakan untuk memodelkan, melatih, serta menguji robot sebelum diterapkan pada robot fisik. Penggunaan simulasi memungkinkan pengendalian dicoba berulang kali, termasuk pada kondisi yang berisiko merusak robot, seperti terjatuh saat naik anak tangga, tanpa membahayakan perangkat keras ataupun *electronic peripherals* pada robot (Collins dkk., 2021; Hwangbo dkk., 2019). Agar hasil simulasi dapat mewakili robot fisik, langkah pertama yang dilakukan adalah menyusun model robot di dalam MuJoCo berdasarkan rancangan mekanik yang telah dibuat.

Rancangan mekanik robot dibuat dalam bentuk model CAD tiga dimensi yang telah dirakit (*assembly*). Gambar 2.12 memperlihatkan model tersebut dalam bentuk gambar urai (*exploded view*), yaitu tampilan ketika setiap komponen dipisahkan dari posisi rakitnya sepanjang arah pemasangannya sehingga seluruh komponen penyusun robot dapat terlihat. Bagian badan terdiri atas badan atas, *bracket* badan atas, baterai beserta dudukannya, empat pipa aluminium 1000mm, badan tengah, *bracket* panel, badan bawah sebagai dudukan *arm*, serta penutup *rod* badan. Pada kedua sisi badan terpasang mekanisme *swing arm* yang tersusun atas *swing arm*, *stopper arm*, motor DDT M1502E, *pulley* stator 100T, *pulley* rotor 30T, *pulley* 25T, *pulley encoder* GT2, *pulley* roda 90T, hub roda, dan ban roda. Komponen-komponen inilah yang menjadi acuan geometri, massa, dan letak sumbu putar pada model simulasi.

[Gambar 2.12 Gambar urai (*exploded view*) model 3D robot dari *file* CAD]

Dari model CAD pada Gambar 2.12 yang sudah dibuat sebelumnya, format robot diubah ke dalam MJCF. Model ini memuat badan, *swing arm*, motor, dan roda beserta massa, momen inersia, serta sendi maupun batas ayunan sudut *arm*. Transmisi *pulley* juga dimodelkan sebagai hubungan antar sendi sehingga putaran stator, rotor, dan roda dapat mengikuti rasio 25T:100T untuk *swing arm* dan 30T:90T untuk penggerak roda.

Struktur model MJCF yang dihasilkan ditunjukkan pada Gambar 2.13. Gambar 2.13(a) memperlihatkan robot utuh yang diwarnai berdasarkan pengelompokan *body* pada MJCF, yaitu *base* (badan), *arm*, *stator*, *rotor*, *wheel*, *encoder*, *limiter-up*, dan *limiter-down*. Komponen CAD yang bergerak bersama digabungkan ke dalam satu *body* sehingga setiap warna mewakili satu benda kaku dengan massa dan momen inersianya sendiri. *Base* terhubung ke lingkungan melalui sendi bebas (*free joint*) dengan enam derajat kebebasan sehingga badan robot dapat berpindah dan miring secara bebas (Google DeepMind, t.t.). Setiap *body* memiliki kerangka koordinat lokal yang digambarkan dengan sumbu x berwarna merah, sumbu y hijau, dan sumbu z biru. Untuk perhitungan kontak, ban tidak menggunakan bentuk *mesh* aslinya, tetapi disederhanakan menjadi silinder tumbukan berjari-jari 254,5mm yang ditandai dengan warna merah transparan.

Gambar 2.13(b) memperlihatkan letak sendi pada *swing arm* kanan dari tampak samping. *Swing arm* berputar terhadap badan melalui sendi engsel di pivot A dengan rentang −125,8° sampai 75,5°, dan titik A ini sekaligus menjadi titik asal kerangka *base*. Stator dan rotor motor berada pada sumbu M yang sama, roda berputar pada sumbu R, dan *pulley encoder* berputar pada sumbu E. Batas ayunan *arm* dimodelkan oleh batang pembatas yang terdiri atas sendi engsel pada pin di badan dan sendi geser dengan rentang −53 sampai +122 mm. Hubungan antar sendi akibat sabuk *pulley* dinyatakan dengan kendala kesetaraan (*equality constraint*), yaitu putaran stator sebesar −*φ*/4 dan putaran *encoder* sebesar (10/3)*φ* terhadap sudut *arm* *φ*, sedangkan putaran roda memenuhi 3*θ*<sub>w</sub> = *θ*<sub>s</sub> + *θ*<sub>m</sub>, dengan *θ*<sub>w</sub>, *θ*<sub>s</sub>, dan *θ*<sub>m</sub> berturut-turut adalah sudut roda, sudut stator, dan sudut rotor relatif terhadap stator (Google DeepMind, t.t.).

[Gambar 2.13 Struktur model MJCF: (a) pengelompokan *body*, kerangka koordinat, dan geometri tumbukan; (b) letak dan jenis sendi pada *swing arm* kanan]

Selain struktur mekanik, karakteristik aktuator dan kontak juga dimasukkan ke dalam model. Motor DDT M1502E yang spesifikasinya telah dijelaskan pada Subbab 2.2.1 dimodelkan dengan torsi yang menurun secara linier dari torsi *stall* hingga nol pada kecepatan putaran 21,99 rad/s, sesuai lembar data motor (Direct Drive Tech, t.t.). Kontak antara ban dan lantai atau anak tangga dihitung oleh MuJoCo dengan koefisien gesek ban 1,6. Simulasi fisika berjalan dengan langkah waktu 0,002 s (500 Hz), sedangkan *controller* bekerja pada frekuensi 50 Hz sehingga setiap satu keputusan *controller* diikuti sepuluh langkah simulasi fisika.

Model yang telah lengkap kemudian ditempatkan di dalam lingkungan simulasi yang berisi lantai datar dan anak tangga, seperti yang ditunjukkan pada Gambar 2.14. Warna model pada simulasi disamakan dengan warna komponen pada model CAD sehingga setiap bagian robot mudah dikenali, baik saat simulasi berjalan maupun pada gambar di dalam laporan. Lingkungan inilah yang selanjutnya digunakan untuk pelatihan dan pengujian robot.

[Gambar 2.14 Model robot di dalam lingkungan simulasi MuJoCo]

MuJoCo juga menjadi lingkungan pelatihan algoritma *Proximal Policy Optimization* (PPO) yang dijalankan melalui Gymnasium dan Stable-Baselines3 sebagaimana dijelaskan pada Subbab 2.3.2 dan 2.3.3. Robot dilatih dalam beberapa tugas, antara lain menyeimbangkan badan, berjalan, berjalan di bidang miring, dan menaiki anak tangga. Agar *policy* tidak hanya cocok untuk satu model yang sempurna, setiap episode diberi variasi acak (*domain randomization*) berupa massa badan ±5%, penguatan motor ±8%, redaman sendi 0,5–2 kali nilai normal, sampai gangguan berupa dorongan pada badan robot (Peng dkk., 2018; Tobin dkk., 2017).

Selain untuk pelatihan, MuJoCo digunakan untuk menguji dan menganalisis robot, yaitu pengujian menaiki anak tangga dengan berbagai tinggi dan jumlah anak tangga, studi pengaruh penambahan massa dan batas ayunan *arm* terhadap kemiringan badan saat memanjat, serta pengamatan visual melalui MuJoCo *viewer*. Tampilan MuJoCo *viewer* saat pengujian ditunjukkan pada Gambar 2.15. Panel di sisi kiri berisi pengaturan simulasi dan visualisasi, seperti menjeda, mengatur ulang, dan mengambil tangkapan layar simulasi, sedangkan panel di sisi kanan menampilkan nilai sendi, sinyal kendali, dan kendala kesetaraan pada model. Bilah informasi di bagian atas menampilkan kondisi robot secara langsung, antara lain fase gerak, kecepatan acuan dan kecepatan aktual, ketinggian roda beserta jumlah anak tangga yang telah dilewati, kemiringan badan, sudut *arm*, dan torsi motor. Dengan tampilan ini, perilaku robot saat menaiki anak tangga dapat diamati secara visual sekaligus dicocokkan dengan nilai numeriknya.

[Gambar 2.15 Tampilan MuJoCo *viewer* saat pengujian menaiki anak tangga]

## 2.5 *Electronic Peripherals*

Sistem elektronik robot dibangun menggunakan bus CAN sebagai jalur komunikasi utama (International Organization for Standardization \[ISO\], 2015). Mikrokontroler terhubung ke bus melalui *transceiver*, sedangkan IMU dan motor berada pada koneksi yang sama (Microchip Technology Inc., 2016). Komputer dapat ikut memantau bus melalui konverter USB-CAN (Openlight Labs, t.t.). Komponen yang digunakan ditunjukkan pada Tabel 2.4 berikut,

**Tabel 2.4 *List* Komponen Elektronik**

| No | Unit | *Type* | Deskripsi | Fungsi |
|---|---|---|---|---|
| 1 | Mikrokontroler | STM32 Nucleo-F446RE | Papan development Nucleo-64 dengan *chip* STM32F446RE (ARM Cortex-M4 dengan FPU, 180 MHz, *flash* 512 KB, SRAM 128 KB). Papan ini memiliki *controller* CAN, antarmuka I<sup>2</sup>C, dan *debugger* ST-LINK bawaan (STMicroelectronics, 2025). | Menjadi pengendali utama robot. Mikrokontroler membaca data sensor (IMU dan *encoder*), menjalankan *loop* kendali, lalu mengirim perintah torsi ke motor melalui CAN bus. |
| 2 | IMU | LP-Research LPMS-CU2 | Sensor inersia 9 sumbu (*gyroscope, accelerometer, magnetometer*) dengan pengolahan orientasi di dalam sensor. Sensor ini memiliki antarmuka CAN dan USB (LP-RESEARCH Inc., t.t.) | Mengukur sudut kemiringan (*pitch*) dan kecepatan robot badan robot. Kedua data ini merupakan masukan utama untuk menjaga keseimbangan dan menjadi bagian dari *observation* kebijakan PPO. |
| 3 | Encoder | AS5600 | Sensor posisi sudut magnetik tanpa kontak dengan resolusi 12 bit (4096 posisi per putaran). Sensor membaca magnet diametral yang berputar di atasnya dan mengirim data melalui I<sup>2</sup>C atau output analog/PWM (ams AG, 2018). | Mengukur sudut absolut sendi yang tidak terbaca langsung oleh *encoder* motor, misalnya sudut *swing arm*. |
| 4 | Modul CAN | MCP2551 | *Transceiver* CAN berkecepatan tinggi (ISO 11898) dari Microchip dengan laju data hingga 1 Mb/s (Microchip Technology Inc., 2016). | Mengubah sinyal logika CAN_TX/CAN_RX dari mikrokontroler menjadi sinyal diferensial CAN_H/CAN_L pada bus, dan sebaliknya. Dengan model ini, mikrokontroler dapat berkomunikasi dengan motor dan IMU dalam satu jaringan CAN. |
| 5 | Konverter USB-CAN | CANable | Adaptor USB ke CAN *open-source* yang terbaca sebagai *port* serial virtual (*firmware* slcan) atau sebagai antarmuka CAN asli di Linux (*firmware* candleLight) (Openlight Labs, t.t.). | Menghubungkan komputer ke bus CAN untuk memantau dan merekam data, mengatur parameter perangkat, dan menguji komunikasi motor tanpa melalui mikrokontroler. |
| 6 | Motor | DDT M1502E_111 | Motor BLDC *direct-drive* dengan *driver* dan *encoder* terintegrasi (resolusi 16384 per putaran). Spesifikasinya: tegangan 24 VDC torsi nominal 2 N.m, torsi *stall ≥* 10 N.m, dan kecepatan tanpa beban 210 rpm (Direct Drive Tech, t.t.). | Aktuator utama robot. Melalui mekanisme diferensial, torsinya menggerakkan roda dan *swing arm* sekaligus. Motor juga mengirim kembali data posisi dan kecepatan porosnya. |

# BAB III METODE PENELITIAN

## 3.1 Lokasi dan Waktu Penelitian

### 3.1.1 Tempat Penelitian

Penelitian dilakukan di ruang Laboratorium Teknik Robotika dan Kecerdasan Buatan yang tersedia di Gedung NANO Kampus C Universitas Airlangga.

### 3.1.2 Waktu Penelitian

Penelitian selama <mark>rentan \_ bulan</mark>, yang dimulai pada bulan Februari 2027 <mark>sampai \_ 2027</mark>

## 3.2 Bahan dan Alat Penelitian

### 3.2.1 Bahan yang Digunakan

Bahan yang digunakan dalam penelitian ini antaranya adalah

a.  STM32 Nucleo F446RE

b.  Module IMU LPMS-CU2

c.  Absolute magnetic encoder AS5600

d.  CAN Bus module MCP 2551

e.  CANUSB

f.  <mark>*Filament* \_\_\_</mark>

### 3.2.2 Alat yang Digunakan

Alat yang digunakan dalam penelitian ini berupa *software* dan *hardware*.

*Hardware* yang digunakan antara lain:

a.  Laptop HP Elitebook dengan prosesor Intel(R) Core(TM) i7-8665U CPU \@1.90Hz, RAM 16GB.

b.  3D printer

c.  Solder

*Software* yang digunakan antara lain:

a.  MuJoCo

b.  Visual Studio Code

c.  Bambu Lab/Creality print

d.  WSL

e.  STM32Cube IDE

### 3.2.3 Variabel Penelitian

Variabel yang digunakan dalam penelitian ini ditunjukkan pada Tabel 3.1.

**Tabel 3.1 Variabel penelitian**

| **Jenis Variabel** | **Variabel**          | **Keterangan**                                                                                                        |
|--------------|------------------|-----------------------------------------|
| Bebas              | Massa                 | Parameter fisik robot.                                                                                                |
| Bebas              | Posisi beban tambahan | Posisi beban yang ditambahkan pada robot, diukur terhadap posisi *pivot*.                                             |
| Bebas              | *Seed*                | Nilai acak yang digunakan untuk memilih kemungkinan *environment* yang memiliki karakteristik sama pada setiap *run*. |
| Terikat            | Tingkat keberhasilan  | Kemampuan robot dalam menyelesaikan misi menaiki anak tangga.                                                         |
| Terikat            | Sudut kemiringan bodi | Perubahan sudut kemiringan robot selama proses pendakian berlangsung.                                                 |
| Terikat            | Waktu tempuh          | Waktu yang dibutuhkan robot untuk menyelesaikan satu kali pendakian anak tangga.                                      |
| Terikat            | Torsi motor           | Besarnya gaya putar (torsi) yang dihasilkan oleh motor.                                                               |
| Kontrol            | Dimensi tangga        | Ukuran yang mencakup panjang, lebar, dan tinggi setiap anak tangga.                                                   |
| Kontrol            | dt                    | Perubahan waktu terhadap aksi robot, yaitu selang waktu antara dua aksi yang berurutan.                               |
| Kontrol            | *Hyperparameter* PPO  | Nilai pengaturan model untuk mengontrol cara model belajar pada algoritma PPO.                                        |
| Kontrol            | Sudut *stopper*       | Batas sudut ayun pada *swing arm* robot.                                                                              |

## 3.3 Prosedur Penelitian

Penelitian ini menggunakan pendekatan kuantitatif dengan metode eksperimen berbasis simulasi. Kemampuan robot diukur dengan besaran numerik, yaitu tingkat keberhasilan, sudut kemiringan badan, waktu tempuh, dan torsi motor (Tabel 3.1), pada skenario yang divariasikan. Pelatihan *policy* dilakukan di simulator MuJoCo karena *reinforcement learning* membutuhkan jutaan langkah percobaan, termasuk ribuan kali robot jatuh, yang tidak aman dan tidak praktis bila dilakukan langsung pada robot fisik. *Policy* hasil pelatihan kemudian diterapkan pada robot asli. Tahapan penelitian ditunjukkan pada Gambar 3.1.

[Gambar 3.1 Diagram Alur Prosedur Penelitian]

### 3.3.1 Identifikasi Masalah dan Studi Literatur

Robot beroda dua yang menyeimbangkan diri dapat bergerak lincah di permukaan datar, tetapi tidak dapat melewati anak tangga karena rodanya tertahan oleh tepi anak tangga. Penambahan aktuator khusus untuk memanjat akan menambah massa, kebutuhan daya, dan kompleksitas kendali. Oleh karena itu, permasalahan yang diangkat dalam penelitian ini adalah bagaimana robot beroda dua dengan mekanisme diferensial satu aktuator pada setiap sisi dapat menjaga keseimbangan sekaligus menaiki anak tangga menggunakan *policy* hasil pelatihan PPO. Uraian lengkap latar belakang dan rumusan masalah terdapat pada Bab I.

### 3.3.2 Perancangan Desain Robot

Perancangan desain robot dilakukan untuk menghasilkan struktur mekanis yang mampu mendukung dua kebutuhan utama, yaitu mempertahankan keseimbangan dan bergerak pada permukaan datar serta melakukan pendakian anak tangga. Robot dirancang menggunakan mekanisme *inverted pendulum* beroda dua yang dilengkapi dengan *swing arm* pada setiap sisi untuk mengubah posisi roda terhadap badan robot. Untuk mendukung pergerakan tersebut, perancangan mencakup mekanisme diferensial, sistem transmisi *pulley* dan *belt*, struktur *swing arm*, serta mekanisme batas ayunan (*stopper*). Selain itu, penempatan sensor juga diperhatikan agar informasi kondisi robot dapat digunakan oleh sistem kendali. Rincian perancangan setiap bagian tersebut dijelaskan pada subbagian berikut.

#### 3.3.2.1 *Differential mechanism*

Robot harus dapat berjalan seimbang di lantai datar sekaligus menaiki anak tangga. Untuk menaiki tangga, posisi roda terhadap badan harus dapat diubah, sehingga dibutuhkan gerakan kedua selain putaran roda. Motor tambahan yang khusus untuk mengayunkan *arm* akan menambah massa, kebutuhan daya, dan jumlah output yang harus dikendalikan. Karena itu, dirancang mekanisme diferensial yang membuat satu motor pada setiap sisi menghasilkan dua keluaran, yaitu putaran roda dan ayunan *arm*, mengikuti prinsip robot pendaki tangga satu aktuator (Takaki dkk., 2013).

Mekanisme ini memanfaatkan kedua bagian motor. Pada pemasangan biasa, stator dibaut pada rangka sehingga torsi reaksinya diserap rangka dan hanya rotor yang menghasilkan gerak. Pada robot ini stator tidak dikunci (*floating stator*), sehingga torsi reaksi stator juga dapat disalurkan menjadi gerakan. Perancangannya dilakukan dengan beberapa tahap berikut:

a.  Motor DDT M1502E dipasang pada *swing arm* di sumbu M, bukan pada badan, agar motor ikut berayun bersama roda.

b.  Stator dipasang pada poros yang ditumpu bantalan di *arm*, sehingga stator bebas berputar terhadap *arm*.

c.  Rotor dibaut ke *pulley* rotor 30T. *Pulley* ini ditumpu bantalan pada penahan *pulley* dan dihubungkan dengan *belt* ke *pulley* roda 90T.

d.  Stator dibaut ke *pulley* stator 100T. *Pulley* ini dihubungkan dengan *belt* ke *pulley* 25T yang terpasang pada badan di *pivot* A.

Hubungan rotor ke roda dan stator ke *pivot* ditunjukkan pada Gambar 3.2, yaitu bagian *swing arm* (*base motor*) dan motor yang dibelah pada bidang horizontal melalui sumbunya. Pada penampang 2D (Gambar 3.2b), garis putus-putus menandai *belt* yang berada di atas bidang potong, sedangkan garis titik-strip menandai sumbu motor (bawah) dan sumbu roda (atas). Dari gambar tersebut terlihat dua jalur gerak dari satu motor. Jalur pertama adalah rotor → *pulley* 30T → *belt* → *pulley* 90T → roda. Jalur kedua adalah stator → *pulley* 100T → *belt* → *pulley* 25T yang tetap di *pivot* A, sehingga putaran stator membuat *swing arm* berayun terhadap badan.

[Gambar 3.2 Motor DDT M1502E dibelah pada bidang horizontal melalui sumbunya: (a) potongan 3D, (b) penampang 2D]

Sesuai hukum ketiga Newton, torsi motor $\tau_m$ pada rotor selalu disertai torsi reaksi yang sama besar dan berlawanan arah pada stator. Dengan rasio 90T/30T = 3 dan 25T/100T = 0,25, torsi tersebut terbagi ke roda, *arm*, dan badan seperti pada Persamaan (3.1).

$$\begin{aligned}&\tau_{\mathrm{roda}} = 3\,\tau_m \\ &\tau_{\mathrm{arm}} = -(3 - 0{,}25)\,\tau_m = -2{,}75\,\tau_m \\ &\tau_{\mathrm{badan}} = -0{,}25\,\tau_m\end{aligned} \tag{3.1}$$

Torsi pada roda menjadi tiga kali torsi motor, torsi pengayun *arm* 2,75 kali, dan badan menerima 0,25 kali sebagai reaksi. Jumlah ketiganya nol karena semuanya merupakan gaya dalam dari satu motor.

Gerakan yang terjadi ditentukan oleh bagian yang hambatannya paling kecil. Di lantai datar roda bebas berputar, sehingga torsi tersalur menjadi gerak maju atau mundur. Saat roda tertahan tepi anak tangga, putaran roda terhambat dan torsi yang sama memutar *arm* terhadap *pivot* A, sehingga badan condong ke depan. Perpindahan antara kedua gerakan ini terjadi tanpa sakelar atau aktuator tambahan, sehingga pengendali cukup mengatur satu torsi pada setiap sisi.

#### 3.3.2.2 *Transmission pulley*

Motor, roda, dan *pivot* terletak pada tiga sumbu yang berbeda, yaitu sumbu motor M, sumbu roda R, dan *pivot* A. Akibatnya, putaran motor tidak dapat diteruskan langsung ke roda maupun ke *pivot*. Untuk menyalurkan putaran antarporos yang berjauhan ini digunakan *pulley* pada setiap poros yang dihubungkan dengan *belt* bergigi (*timing belt*). *Belt* bergigi tidak selip, sehingga perbandingan putaran antarsumbu selalu sama dengan perbandingan jumlah gigi *pulley*. Sifat ini diperlukan karena pembagian torsi pada 3.3.2.1 dan kendala kinematik pada model simulasi mengandalkan rasio yang tetap.

Setiap sisi robot memiliki tiga transmisi, masing-masing dirancang untuk tujuan yang berbeda:

a.  Rotor ke roda (*pulley* 30T → *pulley* 90T, rasio 1:3). Transmisi ini menjembatani jarak 142 mm antara sumbu M dan sumbu R. Rasio 1:3 memperbesar torsi di roda menjadi tiga kali torsi motor, sedangkan kecepatan putar roda turun menjadi sepertiga kecepatan rotor.

b.  Stator ke *pivot* (*pulley* 100T → *pulley* 25T, rasio 4:1). *Pulley* 25T dipasang tetap pada badan di *pivot* A, sejauh 169 mm dari sumbu M. Karena *pulley* ini tidak dapat berputar, stator hanya dapat berputar bila *arm* berayun terhadap badan. Dengan demikian, torsi reaksi stator tersalur menjadi ayunan *arm*. Setiap kali *arm* berputar 1 rad, stator berputar 0,25 rad terhadap *arm*. Rasio ini pula yang menentukan bahwa badan hanya menerima $0{,}25\,\tau_m$ dan *arm* menerima $2{,}75\,\tau_m$.

c.  *Arm* ke *encoder* (*pulley* GT2 100T → *pulley* GT2 30T, rasio 1:10/3). Transmisi ini tidak menyalurkan daya, melainkan dipakai untuk mengukur sudut *arm*. *Pulley* 100T ikut berputar bersama *arm* di *pivot* A dan memutar *pulley* 30T di sumbu E pada badan, 61,4 mm di atas *pivot* A. Sensor AS5600 membaca magnet pada ujung poros *pulley* 30T. Rasio 10/3 memperbesar sudut yang terbaca, sehingga resolusi sudut *arm* naik dari 0,088° menjadi sekitar 0,026°. Konsekuensinya, rentang ayunan *arm* 201,3° menjadi sekitar 671° pada *encoder*, lebih dari satu putaran, sehingga pembacaan sudut harus menghitung jumlah putaran *encoder*.

Ketiga transmisi tersebut ditunjukkan secara terpisah pada Gambar 3.3. Pada setiap panel, *pulley* dan *belt* dari transmisi yang dibahas digambar berwarna penuh, sedangkan bagian lain dibuat semitransparan. Panel (c) dilihat dari sisi dalam robot karena transmisi *encoder* terletak di antara *arm* dan badan, dan bagian yang tidak terhubung dengan transmisi ini disembunyikan.

[Gambar 3.3 Tiga transmisi *pulley* sisi kanan: (a) rotor ke roda, (b) stator ke *pivot*, (c) *arm* ke *encoder*]

Pada model simulasi, *belt* tidak dimodelkan sebagai benda fisik. Hubungan putaran yang dihasilkan *belt* ditulis sebagai kendala kesetaraan (*equality constraint*) antarsendi pada MJCF, seperti pada Persamaan (3.2).

$$\begin{aligned}&q_{\mathrm{stator}} = -0{,}25\,q_{\mathrm{arm}} \\ &3\,q_{\mathrm{roda}} = q_{\mathrm{stator}} + q_{\mathrm{motor}} \\ &q_{\mathrm{encoder}} = 10/3\ q_{\mathrm{arm}}\end{aligned} \tag{3.2}$$

Persamaan pertama berasal dari *pulley* 25T yang tetap pada badan: stator berputar 0,25 kali sudut *arm* dengan arah berlawanan. Pada persamaan kedua, $q_{\mathrm{motor}}$ adalah sudut rotor terhadap stator, yaitu besaran yang dibaca *encoder* motor, sehingga sudut rotor terhadap *arm* adalah $q_{\mathrm{stator}} + q_{\mathrm{motor}}$ dan roda berputar sepertiganya. Persamaan ketiga menyatakan bahwa *encoder* berputar 10/3 kali sudut *arm*.

#### 3.3.2.3 *Swing arm*

Untuk menaiki anak tangga, roda harus dapat diangkat dan dipindahkan terhadap badan, sedangkan saat berjalan di lantai datar roda harus tetap stabil di bawah badan. Kebutuhan ini dipenuhi dengan *swing arm*, yaitu dudukan motor (*base motor*) yang berputar terhadap satu titik *pivot* A pada badan. Roda dipasang di ujung *arm*, sehingga ayunan *arm* mengubah letak roda terhadap badan.

*Arm* dirancang berbentuk pelat segitiga dengan tiga sumbu: *pivot* A, poros motor M, dan poros roda R. Jarak A–R adalah 168 mm, A–M 169 mm, dan M–R 142 mm. Bentuk ini menempatkan motor dan roda pada satu benda kaku yang sama. Akibatnya, jarak M–R dan M–A tidak berubah walaupun *arm* berayun, sehingga *belt* rotor–roda dan *belt* stator–*pivot* tetap tegang di seluruh rentang ayunan. Transmisi *encoder* juga tidak terpengaruh, karena kedua *pulley*-nya berada pada sumbu A dan sumbu E yang jaraknya tetap terhadap badan.

Komponen *swing arm* dikelompokkan menjadi empat bagian menurut fungsinya:

a.  Roda dan *hub*: ban, *hub*, *spoke flange*, *pulley* roda 90T, poros roda, dan bantalan roda. Bagian ini terpasang pada sumbu R dan meneruskan gerak ke lantai.

b.  *Base motor* (*swing arm*): *arm*, penahan *pulley*, *pulley* *encoder* 100T, *stopper* 1, bantalan poros motor, roda, dan *pivot*, serta batang *stopper*. Bagian ini berputar terhadap *pivot* A dan membawa motor serta roda.

c.  Motor dan *pulley*: motor DDT M1502E, *pulley* stator 100T, *pulley* rotor 30T, poros stator, dan poros rotor. Bagian ini terpasang pada sumbu M dan menjadi sumber gerak.

d.  *Base* bodi: badan bawah (*wheel arm body*), poros *pivot*, *pulley* *pivot* 25T, *pulley* *encoder* 30T, dan *stopper* 2. Bagian ini tetap terhadap badan dan menjadi tumpuan *arm*.

Gambar 3.4 menampilkan keempat kelompok tersebut dalam bentuk terurai sepanjang sumbu poros. Garis tipis pada gambar adalah sumbu *pivot* A, sumbu motor M, dan sumbu roda R, sehingga terlihat komponen mana yang terpasang pada sumbu yang sama. Setiap panel menyorot satu kelompok dan membuat kelompok lain semitransparan.

[Gambar 3.4 Susunan *swing arm* dalam bentuk terurai: (a) roda dan *hub*, (b) *base motor*, (c) motor dan *pulley*, (d) *base* bodi]

#### 3.3.2.4 *Stopper models*

Karena *arm* bebas berputar terhadap *pivot* A, ayunannya harus dibatasi. Tanpa batas, *arm* dapat berputar melewati posisi yang aman bagi komponen di sekitarnya, dan ketika roda terangkat dari lantai, *arm* akan berputar tanpa tumpuan. Untuk itu dirancang *limiter* (*stopper* depan) yang membatasi ayunan *arm* secara mekanis.

*Limiter* berupa batang yang ujung bawahnya berengsel pada pin *stopper* di *arm* dan meluncur melalui pin *stopper* di badan. Saat *arm* berayun, batang ikut bergeser di dalam pin badan. Ketika batang mencapai ujung langkahnya, batang tidak dapat bergeser lagi dan *arm* tertahan. Batas ke depan disebut mentok minimal (*stopper* depan) dan batas ke belakang disebut mentok maksimal (*stopper* belakang).

Gambar 3.5 memperlihatkan *limiter* pada tiga posisi *arm*, dilihat dari samping. Titik A adalah poros *pivot* *arm* pada badan, titik R adalah poros roda, dan garis A–R menunjukkan arah *arm*. Batang *limiter* beserta kedua pin *stopper*, poros *pivot*, dan poros roda digambar berwarna penuh, sedangkan komponen lain dibuat semi transparan. Sudut $\varphi$ adalah sudut sendi *arm* pada model simulasi, dengan $\varphi = 0$ pada pose nol MJCF, yaitu posisi ketika semua sendi model bernilai nol.

[Gambar 3.5 Posisi *limiter*: (a) mentok minimal (*stopper* depan), (b) normal, (c) mentok maksimal (*stopper* belakang)]

Rentang ayunan *arm* kanan adalah −125,8° (*stopper* depan) sampai +75,5° (*stopper* belakang), atau 201,3°. Posisi normal saat berdiri adalah +24,8°, yaitu ketika *pivot* A tepat di bawah poros roda (Gambar 3.5b). Pada model simulasi, batang *limiter* dimodelkan sebagai benda tersendiri yang ujungnya disambungkan ke pin *arm* dengan kendala *connect* (kendala yang menyatukan satu titik pada dua benda), sedangkan batas mekanisnya dinyatakan sebagai rentang sendi *arm*. Saat *training*, batas depan dipersempit menjadi −95° (parameter arm_front_deg). *Stopper* depan juga berperan saat menaiki tangga. *Arm* yang bersandar pada *stopper* depan menjadi tumpuan ketika badan condong dan torsi penuh diberikan untuk mengangkat roda.

#### 3.3.2.5 Penempatan sensor

*Policy* membutuhkan tiga jenis informasi untuk menyeimbangkan dan menggerakkan robot: orientasi dan kecepatan sudut badan, sudut setiap *arm*, serta kecepatan putar motor. Kecepatan motor sudah tersedia dari *encoder* internal motor DDT M1502E melalui bus CAN. Karena itu, hanya dua jenis sensor yang perlu ditambahkan, yaitu IMU pada badan dan *encoder* sudut pada setiap *swing arm*. Letak keduanya ditunjukkan pada Gambar 3.6. Panel (a) memperlihatkan seluruh robot, sedangkan panel (b) memperbesar *encoder* *arm* kanan dilihat dari tengah robot.

[Gambar 3.6 Letak sensor: (a) IMU dan *encoder* pada seluruh robot, (b) detail *encoder* *arm* kanan]

IMU LPMS-CU2 dipasang pada pelat badan atas, sekitar 1,08 m di atas *pivot* A. Letak ini mengikuti letak IMU pada robot sebenarnya dan sekaligus menjauhkan IMU dari medan magnet motor. IMU mengukur kecepatan sudut badan dengan giroskop dan menghitung orientasi badan (kemiringan dan arah hadap) dari fusi giroskop, akselerometer, dan magnetometer di dalam sensor. Datanya dikirim melalui bus CAN.

Karena IMU berada jauh dari *pivot*, akselerometer ikut merasakan percepatan tangensial dan sentripetal saat badan bergoyang. Kemiringan yang dihitung dari akselerometer saja menjadi kurang akurat, sehingga filter orientasi pada LPMS perlu diatur agar lebih mengandalkan giroskop. Pada simulasi, ketinggian IMU tidak mengubah masukan *policy*, karena *policy* hanya memakai orientasi dan kecepatan sudut badan, dan keduanya sama di setiap titik pada benda kaku.

*Encoder* sudut *arm* memakai sensor magnetik AS5600. Sensor tidak dipasang pada *arm*, melainkan pada badan di sumbu E, 61,4 mm di atas *pivot* A, sehingga sensor dan kabelnya tidak ikut berayun. Sensor menghadap magnet di ujung poros *pulley* *encoder* 30T. *Pulley* *encoder* 100T yang ikut berputar bersama *arm* memutar *pulley* 30T melalui *belt* GT2 (3.3.2.2). Saat *arm* berayun, magnet ikut berputar dan arah medan magnet yang terbaca AS5600 berubah. Sudut *arm* diperoleh dari sudut *encoder* dibagi 10/3.

Karena *encoder* terpasang pada badan, nilai yang terbaca adalah sudut *arm* relatif terhadap badan. Kecepatan putar roda dihitung dari *encoder* motor dan *encoder* *arm* dengan Persamaan (3.3).

$$\omega_{\mathrm{roda}} = \frac{\omega_{\mathrm{motor}} - 0{,}25\,\omega_{\mathrm{arm}}}{3} \tag{3.3}$$

Suku $0{,}25\,\omega_{\mathrm{arm}}$ mengoreksi putaran stator yang timbul akibat ayunan *arm*, sehingga yang tersisa hanya putaran rotor yang diteruskan ke roda melalui rasio 1:3.

### 3.3.3 Perancangan Elektronik

Selama robot berjalan, *policy* harus menerima data dari lima perangkat, yaitu dua motor, satu IMU, dan dua *encoder* *arm*, lalu mengirim perintah torsi ke kedua motor setiap 20 ms (50 Hz). Jika setiap perangkat dihubungkan ke laptop dengan kabelnya sendiri, jumlah kabel dan *port* bertambah, dan sebagian kabel harus melewati *swing arm* yang terus berayun. Karena itu, sistem elektronik dirancang dengan satu bus CAN sebagai jalur komunikasi bersama. Pemilihan CAN didasarkan pada tiga pertimbangan:

a.  Motor DDT M1502E dan IMU LPMS-CU2 sudah memiliki antarmuka CAN, sehingga keduanya dapat langsung dihubungkan ke bus tanpa konverter tambahan.

b.  CAN mengirim data sebagai sinyal diferensial pada sepasang kabel (CAN_H dan CAN_L), sehingga lebih tahan terhadap derau listrik dari motor dibandingkan sinyal satu kabel.

c.  Semua perangkat disambungkan ke dua kabel yang sama dan setiap pesan membawa identitas pengirimnya, sehingga penambahan perangkat tidak memerlukan *port* baru.

Gambar 3.7 menunjukkan hubungan antarkomponen tersebut. Dua garis sejajar menandai kabel CAN_H dan CAN_L, panah berlabel USB, CAN_TX/CAN_RX, atau I²C menunjukkan jalur data, dan panah berlabel tegangan menunjukkan jalur daya. Regulator DC-DC digambar dengan garis putus-putus karena merupakan komponen tambahan yang tidak tercantum pada Tabel 2.4.

[Gambar 3.7 Diagram koneksi komponen elektronik: bus CAN, jalur data, dan jalur daya]

Peran beberapa komponen beserta antarmukanya dirangkum pada Tabel 3.2.

**Tabel 3.2 Komponen elektronik**

| **Komponen**              | **Peran dalam Sistem**                                                                                  | **Antarmuka**              |
|------------------|------------------------------------|------------------|
| Laptop                    | Menjalankan agen (*policy* PPO hasil *training*) pada 50 Hz: membaca sensor dan mengirim perintah torsi | USB ke CANable             |
| CANable                   | Konverter USB–CAN; menghubungkan laptop ke bus                                                         | USB, CAN                   |
| IMU LPMS-CU2              | Mengirim orientasi dan kecepatan sudut badan                                                            | CAN                        |
| Motor DDT M1502E (2 unit) | Menerima perintah torsi; mengirim posisi dan kecepatan rotor                                            | CAN                        |
| Nucleo-64 STM32F446RE     | Membaca kedua *encoder* *arm*, lalu mengirim sudut *arm* ke bus                                         | CAN (melalui MCP2551), I²C |
| MCP2551                   | *Transceiver*: mengubah sinyal CAN_TX/CAN_RX mikrokontroler menjadi sinyal diferensial CAN_H/CAN_L      | CAN                        |
| AS5600 (2 unit)           | Sensor sudut magnetik pada poros *encoder* *arm* kanan dan kiri                                         | I²C                        |

CAN bus berupa sepasang kabel CAN_H dan CAN_L yang diberi resistor terminasi 120 Ω di kedua ujungnya. Resistor ini menyamakan ujung kabel dengan impedansi karakteristik kabel, sehingga sinyal tidak terpantul kembali ke bus. CANable, IMU, dan kedua motor langsung tersambung ke bus. Laptop tidak memiliki *port* CAN, sehingga dihubungkan ke bus melalui CANable sebagai konverter USB–CAN.

*Encoder* AS5600 hanya memiliki antarmuka I²C, sehingga tidak dapat langsung tersambung ke bus CAN. Untuk itu dipakai Nucleo-64 STM32F446RE sebagai penghubung: Nucleo membaca kedua *encoder* melalui I²C, menghitung sudut *arm*, lalu mengirimkannya sebagai pesan CAN. STM32F446RE sudah memiliki pengendali CAN, tetapi keluarannya berupa sinyal logika CAN_TX dan CAN_RX. *Transceiver* MCP2551 mengubah sinyal logika tersebut menjadi sinyal diferensial CAN_H dan CAN_L. MCP2551 tersambung ke pin CAN1 Nucleo, yaitu PA12 sebagai CAN_TX dan PA11 sebagai CAN_RX.

Kedua AS5600 memiliki alamat I²C yang sama dan tidak dapat diubah, sehingga keduanya tidak dapat berbagi satu bus I²C. Masalah ini diatasi dengan memasang keduanya pada dua bus I²C terpisah di Nucleo, yaitu I²C1 untuk *arm* kanan dan I²C2 untuk *arm* kiri.

Dengan susunan ini, satu siklus kendali berjalan sebagai berikut. Laptop membaca pesan IMU, pesan kedua motor, dan pesan sudut *arm* dari bus melalui CANable. Laptop lalu menyusun masukan *policy* (19 nilai pada Misi 1 dan 22 nilai pada Misi 2) dengan fungsi yang sama seperti di simulasi. Dari masukan tersebut, *policy* menghitung dua aksi, dan aksi tersebut dikali 10 N·m menjadi perintah torsi motor kanan dan kiri. Kemudian laptop mengirim perintah torsi ke kedua motor melalui bus. *Policy* dijalankan di laptop agar kode penyusun masukan dan jaringan saraf yang dipakai sama persis dengan saat *training*. Dengan begitu, perbedaan antara simulasi dan robot nyata hanya berasal dari sensor dan dinamika robot, bukan dari perangkat lunak.

Baterai 24 V menjadi satu-satunya sumber daya robot. Kedua motor dicatu langsung dari baterai karena motor menarik arus terbesar dan bekerja pada tegangan baterai. Nucleo dan IMU bekerja pada tegangan rendah, sehingga regulator DC-DC dipakai untuk menurunkan 24 V menjadi 5 V. Nucleo kemudian meneruskan 5 V ke MCP2551 sesuai tegangan kerja *transceiver* tersebut, dan 3,3 V dari regulator pada papan Nucleo ke kedua AS5600. AS5600 dicatu 3,3 V agar level sinyal I²C-nya sama dengan level logika STM32F446RE. Laptop memakai baterainya sendiri, dan CANable mendapat daya dari *port* USB laptop.

### 3.3.4 Perancangan *Software*

Perangkat lunak dirancang untuk tiga tugas: melatih *policy* PPO di lingkungan simulasi, menyimpan *policy* hasil pelatihan, lalu menjalankannya pada robot asli. Pada robot asli yang dijalankan bukan proses pelatihan, melainkan *policy* yang sudah jadi. Informasi sensor diolah menjadi *observation*, *policy* menghasilkan aksi, lalu aksi diubah menjadi perintah torsi motor. Subbab ini terdiri atas enam bagian, yaitu arsitektur perangkat lunak, lingkungan simulasi, *observation* dan *action space*, *reward function*, konfigurasi PPO, serta tahap pelatihan dan penerapan *policy*.

#### 3.3.4.1 Arsitektur perangkat lunak

Gambar 3.8 memperlihatkan alur kerja perangkat lunak dari simulasi sampai robot asli. Alur ini terbagi menjadi jalur pelatihan dan jalur penerapan.

[Gambar 3.8 Arsitektur perangkat lunak: jalur pelatihan di simulasi dan jalur penerapan pada robot asli]

Jalur pelatihan dijalankan di komputer dengan Python dan terdiri atas empat bagian:

a.  Model robot dan lingkungan MuJoCo. MuJoCo memuat model robot (robot.xml), lantai, dan anak tangga, lalu menghitung dinamika robot serta kontak ban dengan lantai dan tepi anak tangga.

b.  Gymnasium. Gymnasium membungkus simulasi menjadi lingkungan pembelajaran dengan dua fungsi, yaitu *reset* dan *step*. Di dalamnya diatur observasi yang diterima agen, aksi yang diberikan agen, *reward*, serta awal dan akhir episode.

c.  PPO dari Stable-Baselines3. PPO menjalankan delapan lingkungan secara paralel, mengumpulkan pengalaman, lalu memperbarui jaringan aktor dan *critic*.

d.  *Policy* hasil pelatihan. *Policy* terbaik disimpan sebagai berkas best_model.zip untuk dipakai kembali.

Jalur penerapan dijalankan oleh program C/C++ di laptop yang terpasang pada robot dan juga terdiri atas empat bagian:

a.  Sensor robot. IMU LPMS-CU2, *encoder* *arm* AS5600 (dibaca oleh Nucleo), dan *encoder* internal motor mengirim datanya melalui bus CAN.

b.  Pengolahan observasi. Data sensor disusun menjadi vektor masukan dengan aturan yang sama persis dengan aturan di simulasi.

c.  Inferensi *policy*. Hanya jaringan aktor yang dijalankan. Bobotnya diekspor sekali dari best_model.zip.

d.  Perintah torsi. Aksi dikali 10 N·m, lalu dikirim ke motor kanan dan kiri melalui bus CAN. Motor menggerakkan robot, dan sensor membaca keadaan baru pada siklus berikutnya.

Kedua jalur memakai bahasa pemrograman yang berbeda karena kebutuhannya berbeda. Pelatihan memerlukan pustaka PPO, jaringan saraf, dan simulator yang tersedia lengkap di Python. Penerapan hanya memerlukan perhitungan maju jaringan aktor setiap 20 ms. Pekerjaan ini cukup ditulis di C/C++, sehingga waktunya dapat dijaga tetap dan robot tidak memerlukan Python maupun PyTorch. Penghubung kedua jalur hanya dua hal, yaitu bobot aktor dan aturan penyusun observasi. Keduanya harus identik agar *policy* menerima masukan yang sama dengan saat dilatih.

*Tools* yang digunakan pada kedua jalur ditunjukkan pada Tabel 3.3. Seluruh pelatihan berjalan di WSL2 dan hanya memakai CPU, karena jaringan *policy* berukuran kecil sehingga waktu komputasi didominasi oleh simulasi fisika.

**Tabel 3.3 *Tools* perangkat lunak**

| ***Tools***       | **Versi**                | **Peran**                                                                                                            |
|---------------|------------------|---------------------------------------|
| WSL 2 (Ubuntu)    | —                      | Lingkungan Linux tempat pelatihan dijalankan                                                                         |
| Python            | 3.13                     | Bahasa untuk lingkungan simulasi dan pelatihan                                                                       |
| MuJoCo            | ≥ 3.3 (diuji pada 4.0.1) | Mesin fisika: memuat model robot dan menghitung dinamika serta kontak                                                |
| Gymnasium         | ≥ 1.0                    | Antarmuka lingkungan (*reset*, *step*, observasi, aksi, *reward*)                                                    |
| Stable-Baselines3 | ≥ 2.4                    | Implementasi PPO, normalisasi *reward*, dan 8 lingkungan paralel                                                     |
| PyTorch           | ≥ 2.3                    | Jaringan aktor dan *critic* beserta *optimizer* Adam                                                                 |
| C/C++             | —                      | Program penerapan di laptop robot: membaca bus CAN, menyusun observasi, inferensi aktor, dan mengirim perintah torsi |

#### 3.3.4.2 Perancangan lingkungan simulasi

Bentuk dan susunan mekanis robot sudah dibahas pada 3.3.2. Bagian ini menjelaskan bagaimana model tersebut dipakai dan diatur sebagai lingkungan pembelajaran. Gambar 3.9 memperlihatkan lingkungan Misi 2 pada MuJoCo saat episode dimulai.

[Gambar 3.9 Lingkungan simulasi Misi 2 pada MuJoCo saat episode dimulai]

Lingkungan yang dipakai berbeda untuk kedua misi. Misi 1 hanya memakai lantai datar, sedangkan Misi 2 menambahkan satu anak tangga di depan robot dengan dimensi seperti pada Tabel 3.4.

**Tabel 3.4 Geometri lingkungan simulasi**

| **Elemen**                                                                                                                                | **Ukuran**                                                                                                      |
|------------------------------------------|------------------------------|
| Lantai                                                                                                                                    | Bidang datar tak berhingga                                                                                      |
| Tinggi anak tangga $h$                             | 13 cm                                                                                                           |
| Lebar anak tangga (arah samping robot)                                                                                                    | 1,8 m                                                                                                           |
| Dataran di atas anak tangga                                                                                                               | Panjang 4 m setelah injakan 0,5–0,6 m                                                                          |
| Jarak poros roda ke tepi saat ban menyentuh tepi, $d = \sqrt{2rh - h^2}$ | 22,17 cm ($r$ = 25,4 cm) |
| Jarak awal robot ke titik sentuh                                                                                                          | Acak 0,30–0,90 m                                                                                               |

Anak tangga dibuat dari balok yang dipindahkan saat episode dimulai, sehingga tinggi dan letaknya dapat diubah tanpa memuat ulang model.

Selain geometri, perilaku fisik lingkungan ditentukan oleh parameter simulasi pada Tabel 3.5. Kondisi berat pada tabel tersebut adalah pengaturan pengacakan yang lebih lebar untuk tahap B pelatihan Misi 2 (3.3.4.6).

**Tabel 3.5 Parameter simulasi**

| **Parameter**                                         | **Nilai**                                                                                 |
|--------------------------------|----------------------------------------|
| Gravitasi                                             | 9,81 m/s² ke arah −z                                                                      |
| Langkah fisika                                        | 2 ms (500 Hz), integrator *implicitfast*                                                  |
| Frekuensi *policy*                                    | 50 Hz; setiap aksi ditahan selama 10 langkah fisika                                       |
| Gesekan ban                                           | 1,6 (Misi 1); acak 2,0–2,4 (Misi 2); acak 1,8–2,4 (Misi 2 kondisi berat)                |
| Gesekan lantai dan anak tangga                        | 0,3                                                                                       |
| Massa total robot                                     | 22,64 kg (termasuk baterai 2 kg pada 0,85 m dan beban 3 kg pada 1,05 m di atas *pivot* A) |
| Batas ayunan *arm*                                    | −95° sampai +75,5°                                                                        |
| Torsi motor                                           | Maksimum 10 N·m, turun linear ke nol pada 21,99 rad/s searah putaran                      |
| Jeda motor (selang antara perintah dan torsi bekerja) | Acak 0–8 ms (0–16 ms pada kondisi berat)                                                |
| Lingkungan paralel                                    | 8                                                                                         |

MuJoCo memakai nilai gesekan terbesar dari dua benda yang bersentuhan. Karena gesekan lantai dan anak tangga dibuat rendah (0,3), gesekan kontak ditentukan oleh nilai gesekan ban. Gesekan ban Misi 2 diatur di atas 1,79, yaitu gesekan minimum agar roda dapat naik ke tepi anak tangga 13 cm tanpa selip ($\mu_{\mathrm{min}} = d/(r - h)$). Langkah fisika 2 ms dipilih agar kontak ban dengan tepi anak tangga stabil, sedangkan frekuensi *policy* 50 Hz disamakan dengan siklus kendali di robot asli.

Saat dimuat ke simulator, model robot dilengkapi dengan beberapa tambahan khusus untuk pelatihan. Massa setiap bagian disesuaikan dengan model massa robot, massa baterai dan beban dipasang pada badan, *stopper* depan *arm* dipersempit menjadi −95°, dan geometri tabrakan sederhana ditambahkan pada badan, *arm*, dan motor agar kontak badan dengan lantai dapat dikenali saat robot jatuh.

Agar *policy* tidak bergantung pada satu nilai parameter tertentu, setiap episode pelatihan diberi pengacakan seperti pada Tabel 3.6. Tahap A dan tahap B adalah dua tahap pelatihan Misi 2 yang dijelaskan pada 3.3.4.6.

**Tabel 3.6 Pengacakan parameter pada setiap episode**

| **Besaran**             | **Misi 1 dan Tahap A Misi 2** | **Kondisi Berat (Tahap B Misi 2)** |
|----------------------|-----------------------|---------------------------|
| Massa badan             | × 0,95–1,05                  | × 0,85–1,15                       |
| *Gain* motor            | × 0,92–1,08                  | × 0,85–1,15                       |
| Redaman sendi           | × 0,5–2,0                    | × 0,5–2,0                         |
| Tinggi baterai (Misi 1) | 0,75–1,05 m                  | —                                |

Setiap pembacaan sensor juga diberi derau Gaussian dengan simpangan baku 0,01 untuk vektor arah atas, 0,03 rad/s untuk giroskop, 0,003 rad untuk sudut *arm*, 0,05 rad/s untuk kecepatan *arm* dan roda, serta 0,01 rad untuk arah hadap.

Dengan lingkungan dan parameter tersebut, setiap episode dimulai dari kondisi berikut:

a.  Misi 1. Robot berdiri di lantai datar dengan arah hadap acak, sudut *arm* netral ± 8°, dan kemiringan badan ± 4°. Perintah kecepatan maju dan laju belok diganti secara acak setiap 2–4 s sesuai level kurikulum, lalu berubah halus dengan percepatan maksimum 1 m/s² dan 3 rad/s². Pada level dorongan, robot menerima satu atau dua gaya dorong selama 0,10–0,20 s pada titik 0,45 m di atas *pivot* A.

b.  Misi 2. Robot diam berdiri dengan sudut *arm* netral ± 8° dan kemiringan badan ± 4° pada jarak 0,30–0,90 m sebelum titik sentuh. Perintah maju 0,3–0,5 m/s dinaikkan dengan percepatan 1 m/s², lalu diubah menjadi nol setelah roda melewati tepi anak tangga sejauh 0,45 m. Sakelar mode memanjat bernilai 1.

Episode kemudian berjalan sampai salah satu kondisi penghentian pada Tabel 3.7 terpenuhi.

**Tabel 3.7 Kondisi penghentian episode**

| **Kondisi**     | **Misi 1**                 | **Misi 2**                                             |
|---------------|----------------------|------------------------------------|
| Jatuh           | Kemiringan badan \> 65°    | Kemiringan badan \> 75°                                |
| Keluar lintasan | —                        | Simpangan samping \> 1 m                               |
| Waktu habis     | 10 s (500 langkah)         | 12 s (600 langkah); 6 s pada episode pendek tahap B    |
| Berhasil        | Dinilai pada akhir episode | Episode diakhiri 1 s setelah robot dinyatakan berhasil |

Batas jatuh Misi 2 dibuat lebih longgar karena badan memang harus condong saat memanjat. Kriteria berhasil kedua misi adalah sebagai berikut:

a.  Misi 1 tanpa dorongan: robot tidak jatuh, rata-rata galat kecepatan \< 0,20 m/s, dan rata-rata galat arah hadap \< 0,25 rad. Dengan dorongan: robot tidak jatuh dan pada 1,5 s terakhir rata-rata kemiringan \< 8° serta galat kecepatan \< 0,30 m/s.

b.  Misi 2: kedua roda sudah naik ke atas anak tangga, robot sudah diperintah berhenti, lalu selama 1 s berturut-turut kemiringan badan \< 8°, laju condong \< 0,8 rad/s, dan galat kecepatan \< 0,30 m/s.

#### 3.3.4.3 Perancangan *observation* dan *action space*

*Observation space* adalah informasi yang diterima agen, sedangkan *action space* adalah tindakan yang dihasilkan agen. Gambar 3.10 memperlihatkan bagaimana informasi kondisi robot dari sensor diubah menjadi perintah torsi motor.

[Gambar 3.10 Aliran data sensor menjadi perintah torsi motor]

Pada sisi masukan, agen menerima 19 besaran. Semuanya berasal dari sensor yang benar-benar terpasang di robot (IMU, *encoder* *arm*, dan *encoder* motor) atau dari perintah operator, sehingga observasi yang sama dapat disusun di simulasi maupun di robot asli. Di dalam program, ke-19 besaran disusun oleh satu fungsi (shared/obs.py) dengan urutan seperti pada Tabel 3.8.

**Tabel 3.8 Besaran observasi**

| **No.** | **Besaran Observasi**                                                                                                        | **Sumber Informasi**                  | **Satuan** | **Skala** | **Rentang Besaran** |
|------|----------------------|------------------|--------|--------|-----------|
| 1       | Komponen x vektor arah atas dalam kerangka badan                                                                             | IMU (orientasi)                       | —        | 1         | −1 s.d. 1           |
| 2       | Komponen y vektor arah atas dalam kerangka badan                                                                             | IMU (orientasi)                       | —        | 1         | −1 s.d. 1           |
| 3       | Komponen z vektor arah atas dalam kerangka badan                                                                             | IMU (orientasi)                       | —        | 1         | −1 s.d. 1           |
| 4       | Kecepatan sudut badan sumbu x (guling)                                                                                       | IMU (giroskop)                        | rad/s      | 0,25      | ±20                 |
| 5       | Kecepatan sudut badan sumbu y (condong)                                                                                      | IMU (giroskop)                        | rad/s      | 0,25      | ±20                 |
| 6       | Kecepatan sudut badan sumbu z (belok)                                                                                        | IMU (giroskop)                        | rad/s      | 0,25      | ±20                 |
| 7       | Sudut *arm* kanan                                                                                                            | *Encoder* *arm*                       | rad        | 1         | −1,66 s.d. 1,32     |
| 8       | Sudut *arm* kiri                                                                                                             | *Encoder* *arm*                       | rad        | 1         | −1,66 s.d. 1,32     |
| 9       | Kecepatan sudut *arm* kanan                                                                                                  | *Encoder* *arm*                       | rad/s      | 0,15      | ±33                 |
| 10      | Kecepatan sudut *arm* kiri                                                                                                   | *Encoder* *arm*                       | rad/s      | 0,15      | ±33                 |
| 11      | Kecepatan roda kanan terhadap *arm*                                                                                          | *Encoder* motor dan *encoder* *arm*   | rad/s      | 0,15      | ±33                 |
| 12      | Kecepatan roda kiri terhadap *arm*                                                                                           | *Encoder* motor dan *encoder* *arm*   | rad/s      | 0,15      | ±33                 |
| 13      | Aksi sebelumnya motor kanan                                                                                                  | Keluaran *policy* langkah sebelumnya  | —        | 1         | −1 s.d. 1           |
| 14      | Aksi sebelumnya motor kiri                                                                                                   | Keluaran *policy* langkah sebelumnya  | —        | 1         | −1 s.d. 1           |
| 15      | Perintah kecepatan maju $v_{\mathrm{ref}}$              | Operator                              | m/s        | 1         | −0,5 s.d. 0,7       |
| 16      | Perintah laju belok $\omega_{\mathrm{ref}}$                  | Operator                              | rad/s      | 1         | −1 s.d. 1           |
| 17      | Galat arah hadap                                                                                                             | IMU (*yaw*) dan arah acuan            | rad        | 1         | −0,6 s.d. 0,6       |
| 18      | Sakelar mode memanjat                                                                                                        | Operator                              | —        | 1         | 0 atau 1            |
| 19      | Jarak titik berat di depan poros roda $x_G$ | Dihitung dari IMU dan *encoder* *arm* | m          | 5         | ±1                  |

Nilai yang masuk ke jaringan adalah besaran dikali skalanya, lalu dibatasi ke rentang \[−5, 5\]. Skala dipilih agar setiap masukan berorde satu, sehingga tidak ada masukan yang mendominasi lapisan pertama jaringan. Selain skala tetap dan pembatasan ini, tidak ada prapemrosesan lain: observasi tidak dinormalisasi dengan statistik berjalan, sehingga robot asli cukup memakai skala yang sama.

Beberapa besaran tersebut dijelaskan sebagai berikut:

a.  Vektor arah atas (No. 1–3) adalah arah gravitasi yang dilihat dari kerangka badan, dihitung dari kuaternion orientasi IMU. Saat badan tegak, nilainya (0, 0, 1). Besaran ini dipakai sebagai pengganti sudut kemiringan karena nilainya kontinu di semua orientasi, termasuk saat badan condong jauh ketika memanjat, dan tidak memiliki loncatan dari +180° ke −180°.

b.  Kecepatan roda (No. 11–12) dihitung dari *encoder* motor dan *encoder* *arm* dengan Persamaan (3.3), karena *encoder* motor membaca putaran rotor terhadap stator (3.3.2.2).

c.  Galat arah hadap (No. 17) adalah selisih antara arah hadap badan dari IMU dan arah acuan. Arah acuan adalah integral perintah laju belok, dibatasi paling jauh 0,6 rad dari arah sebenarnya.

d.  Sakelar mode memanjat (No. 18) adalah masukan dari operator, bukan dari sensor. Nilainya 1 pada Misi 2.

e.  Jarak titik berat $x_G$ (No. 19) tidak diukur langsung, tetapi dihitung dari kemiringan badan $\theta$ dan rata-rata sudut *arm* $\varphi$ dengan persamaan dua batang pada Persamaan (3.4). Koefisiennya dicocokkan dengan metode kuadrat terkecil terhadap model massa simulasi: $a_1$ = 0,3125, $a_2$ = −0,0007, $b_1$ = −0,0701, dan $b_2$ = 0,0577 m.

$$x_G(\theta,\varphi) = a_1 \sin\theta + a_2 \cos\theta + b_1 \sin(\theta+\varphi) + b_2 \cos(\theta+\varphi) \tag{3.4}$$

*Policy* Misi 2 memiliki 22 masukan, yaitu ke-19 besaran di atas ditambah 3 masukan acuan kemiringan yang dipakai selama pelatihan peniruan (3.3.4.6). Pada *policy* akhir, ketiga masukan tambahan ini selalu bernilai nol, sehingga di robot asli cukup diisi nol.

Dari observasi tersebut, agen menghasilkan dua nilai aksi kontinu, satu untuk setiap motor. Aksi dibatasi ke rentang \[−1, 1\], lalu dikali torsi maksimum motor 10 N·m seperti pada Tabel 3.9.

**Tabel 3.9 Besaran aksi**

| **No.** | **Aksi**                                                                                | **Rentang** | **Konversi**                                                                                | **Diteruskan ke**      |
|------|-----------|---------------|-----------------|-------------------------|
| 1       | $a_R$ | −1 s.d. 1   | $\tau_R = 10 \cdot a_R$ N·m | Motor DDT M1502E kanan |
| 2       | $a_L$ | −1 s.d. 1   | $\tau_L = 10 \cdot a_L$ N·m | Motor DDT M1502E kiri  |

Torsi $\tau$ adalah torsi antara rotor dan stator motor. Melalui mekanisme diferensial, torsi ini terbagi menjadi $3\tau$ pada roda, $-2{,}75\tau$ pada *arm*, dan $-0{,}25\tau$ pada badan (3.3.2.1). Pada pelatihan, aksi diambil secara acak dari distribusi Gaussian di sekitar keluaran aktor agar robot mencoba variasi aksi. Pada robot asli, aksi yang dipakai adalah keluaran rata-rata aktor, sehingga perilakunya deterministik. Di simulasi, torsi juga dibatasi oleh kurva torsi–kecepatan motor, yaitu torsi maksimum yang turun linear seiring naiknya kecepatan putar (Tabel 3.5), sedangkan di robot asli batas ini dijalankan oleh motor itu sendiri.

#### 3.3.4.4 Perancangan *reward function*

Kedua misi memakai bentuk *reward* yang berbeda karena sifat tugasnya berbeda. Misi 1 memakai *reward* padat yang dihitung setiap langkah, karena keseimbangan dan pelacakan perintah dapat dinilai dari keadaan sesaat. Misi 2 memakai *reward* yang terutama ditentukan oleh hasil akhir episode, karena memanjat adalah urutan gerakan yang di tengahnya tampak buruk menurut ukuran sesaat, yaitu badan harus condong jauh dan robot berhenti maju di depan anak tangga. Pada percobaan awal dengan *reward* padat, *policy* berhenti mencoba memanjat karena condong jauh dihukum lebih berat daripada diam di depan anak tangga.

Untuk Misi 1, *reward* pada setiap langkah $t$ dihitung dengan Persamaan (3.5), dengan gerbang tegak $g$ pada Persamaan (3.6).

$$\begin{aligned}&r_t = 0{,}6 \cdot 1/2\,(1+\cos\theta) + g\left[e^{-\left(\frac{v-v_{\mathrm{ref}}}{0{,}2}\right)^2} - 0{,}6\min(|v-v_{\mathrm{ref}}|,1) - \min(|e_\psi|,1)\right. \\ &\left. - 0{,}02\min(q^2,25) - 0{,}2\min(n_k,2)\right] - 0{,}01\,\overline{a^2} - 0{,}05\,\overline{(a-a^{\prime})^2} \\ &- 0{,}05\,\overline{\left(\frac{\left(|\tau|-2\right)^{+}}{8}\right)^{2}} + 0{,}2\end{aligned} \tag{3.5}$$

$$g = \exp\left[-\left(\frac{\theta}{20^\circ}\right)^2\right] \tag{3.6}$$

Saat kemiringan melebihi 65°, robot mendapat *reward* −20 sekali dan episode berhenti. Arti setiap variabel dan pengaruhnya terhadap perilaku agen ditunjukkan pada Tabel 3.10.

**Tabel 3.10 Variabel *reward* Misi 1**

| **Variabel**                                                                                                                                                                       | **Arti**                                                                                                    | **Pengaruh terhadap Perilaku Agen**                                                                                                                             |
|----------|-------------------------------|-------------------------------|
| $\theta$                                                                                         | Kemiringan badan terhadap vertikal                                                                          | Suku $0{,}6 \cdot 1/2\,(1 + \cos\theta)$ bernilai maksimum 0,6 saat tegak, mendorong badan tetap tegak      |
| $g$                                                                                         | Gerbang tegak: 1 saat tegak, 0,37 pada 20°, 0,02 pada 40°                                                   | Suku dalam kurung hanya berarti saat badan hampir tegak, sehingga agen mendahulukan keseimbangan daripada mengejar perintah                                     |
| $v$, $v_{\mathrm{ref}}$ | Kecepatan maju dan perintah kecepatan (m/s)                                                                 | Suku Gaussian memberi *reward* tinggi bila kecepatan tepat; suku linear tetap memberi arah perbaikan saat galatnya besar                                        |
| $e_\psi$                                                                                            | Galat arah hadap (rad)                                                                                      | Membuat robot menghadap sesuai perintah laju belok                                                                                                              |
| $q$                                                                                         | Laju condong badan (rad/s)                                                                                  | Meredam ayunan badan; $q^2$ dibatasi 25 agar satu lonjakan tidak mendominasi |
| $n_k$                                                                                            | Jumlah kontak badan, *arm*, atau motor dengan lantai                                                        | Menghukum bagian robot selain ban yang menyentuh lantai                                                                                                         |
| $a$, $a^{\prime}$ | Aksi sekarang dan aksi sebelumnya (garis atas = rata-rata kedua motor)                                      | Menghemat energi dan membuat torsi halus sehingga motor dan *belt* tidak bergetar                                                                               |
| $\tau$                                                                                         | Torsi motor (N·m); $(x)^+ = \max(x, 0)$ | Wakil pemanasan motor: menghukum torsi di atas torsi kontinu 2 N·m                                                                                              |
| +0,2                                                                                                                                                                               | *Reward* hidup per langkah                                                                                  | Bertahan 500 langkah tanpa jatuh bernilai +100, sehingga jatuh selalu merugikan                                                                                 |

Pada keadaan ideal, *reward* per langkah mendekati 0,6 + 1,0 + 0,2 = 1,8.

Berbeda dengan Misi 1, *reward* Misi 2 terutama berasal dari hasil akhir episode. *Reward* Misi 2 pada setiap langkah $t$ dihitung dengan Persamaan (3.7), dengan arti setiap variabel pada Tabel 3.11.

$$\begin{aligned}&r_t = 0{,}5\,\frac{\Delta z_t^{+}}{0{,}01\ \mathrm{m}} + 100\,\mathbf{1}_{\mathrm{berhasil}} - 0{,}01\,\overline{a^2} \\ &- 0{,}02\,\overline{(a-a^{\prime})^2} - \left(50 + R_{\mathrm{naik}}\right)\mathbf{1}_{\mathrm{gagal}}\end{aligned} \tag{3.7}$$

**Tabel 3.11 Variabel *reward* Misi 2**

| **Variabel**                                                                                                                                                                       | **Arti**                                                                                               | **Pengaruh terhadap Perilaku Agen**                                                                                                                                                             |
|----------|-------------------------------|-------------------------------|
| $\Delta z_t^{+}$                                                                                            | Kenaikan tinggi baru dari roda yang lebih rendah (m), hanya bila melampaui tinggi tertinggi sebelumnya | Memberi petunjuk kemajuan: total +6,5 untuk anak tangga 13 cm. Diukur dari roda yang lebih rendah agar kedua roda harus naik, dan dibayar sekali agar tidak dapat dikumpulkan dengan naik-turun |
| $\mathbf{1}_{\mathrm{berhasil}}$                                                                                           | Bernilai 1 sekali saat robot diam seimbang 1 s di atas anak tangga                                     | Tujuan utama: bonus +100                                                                                                                                                                        |
| $a$, $a^{\prime}$ | Aksi sekarang dan aksi sebelumnya                                                                      | Menghemat energi dan menghaluskan torsi                                                                                                                                                         |
| $\mathbf{1}_{\mathrm{gagal}}$                                                                                           | Bernilai 1 saat robot jatuh, atau saat waktu habis tanpa berhasil pada tahap B                         | Kegagalan bernilai −50                                                                                                                                                                          |
| $R_{\mathrm{naik}}$                                                                                            | Jumlah *reward* kenaikan yang sudah diterima                                                           | Ditarik kembali saat gagal, sehingga setiap kegagalan bernilai total −50 apa pun yang sudah dicapai                                                                                             |

Dengan susunan ini, keberhasilan bernilai sekitar +106, sedangkan jatuh, berhenti di depan anak tangga, atau jatuh setelah sebagian roda naik semuanya bernilai −50. Satu-satunya cara memperoleh *return* (jumlah *reward* selama satu episode) yang positif adalah berhasil naik lalu diam seimbang. Hukuman waktu habis mencegah agen "bermain aman" dengan diam di depan anak tangga sampai episode berakhir.

Gambar 3.11 memperlihatkan bentuk suku-suku *reward* Misi 1 dan jumlah *reward* Misi 2 per episode menurut hasilnya.

[Gambar 3.11 Desain *reward*: (a) suku *reward* Misi 1 per langkah, (b) jumlah *reward* Misi 2 per episode menurut hasil.]

#### 3.3.4.5 Konfigurasi PPO

Bagian ini menjelaskan konfigurasi yang benar-benar dipakai dalam pelatihan, yaitu struktur jaringan aktor dan *critic* serta parameter pelatihannya. Cara kerja PPO sudah dibahas pada Bab II.

Agen memakai dua jaringan terpisah dengan ukuran yang sama, seperti pada Gambar 3.12 dan Tabel 3.12. Aktor menghasilkan aksi, sedangkan *critic* memperkirakan nilai keadaan (*state value*) dan hanya dipakai selama pelatihan.

[Gambar 3.12 Arsitektur jaringan aktor dan *critic*]

**Tabel 3.12 Struktur jaringan aktor dan *critic***

| **Bagian**                | **Aktor**                                                                                                                        | ***Critic***                                                                                                     |
|---------------------|-------------------------------|---------------------|
| Masukan                   | 22 observasi (19 pada Misi 1)                                                                                                    | Sama dengan aktor                                                                                                |
| Lapisan tersembunyi 1     | 256 neuron, ELU                                                                                                                  | 256 neuron, ELU                                                                                                  |
| Lapisan tersembunyi 2     | 128 neuron, ELU                                                                                                                  | 128 neuron, ELU                                                                                                  |
| Keluaran                  | Rata-rata aksi $\mu$ (2 nilai)               | Nilai keadaan $V(o)$ (1 nilai) |
| Parameter tambahan        | $\log\sigma$ (2 nilai, tidak bergantung pada masukan) | —                                                                                                              |
| Distribusi aksi           | Gaussian $\mathcal{N}(\mu, \sigma^2)$                                | —                                                                                                              |
| Jumlah parameter (Misi 2) | 39.044                                                                                                                           | 38.913                                                                                                           |
| Dipakai di robot asli     | Ya, hanya $\mu$                              | Tidak                                                                                                            |

Aktor dan *critic* tidak berbagi lapisan karena skala keluarannya sangat berbeda: keluaran aktor berorde satu, sedangkan nilai $V$ dapat mencapai puluhan. ELU dipilih karena keluarannya halus dan turunannya tidak nol untuk masukan negatif, sehingga torsi tidak melompat ketika masukan berubah sedikit dan tidak ada neuron yang berhenti belajar. Ukuran 256 dan 128 neuron cukup untuk memetakan 22 masukan ke 2 aksi, tetapi tetap kecil. Oleh karena itu, satu perhitungan aktor hanya membutuhkan sekitar 38.700 perkalian sehingga mudah dijalankan pada 50 Hz.

Kedua jaringan dilatih dengan parameter PPO pada Tabel 3.13. Misi 2 tahap B memakai parameter yang lebih hati-hati karena pelatihan dimulai dari *policy* yang sudah hampir selalu berhasil (3.3.4.6).

**Tabel 3.13 Parameter pelatihan PPO**

| **Parameter**                                                                                            | **Misi 1**                                                                                                        | **Misi 2 (Tahap B)**                                                                                           |
|------------------------------|----------------------|--------------------|
| Lingkungan paralel (n_envs)                                                                              | 8                                                                                                                 | 8                                                                                                              |
| Langkah per lingkungan per putaran (n_steps)                                                             | 512                                                                                                               | 1.024                                                                                                          |
| Data per putaran                                                                                         | 4.096 langkah                                                                                                     | 8.192 langkah                                                                                                  |
| Ukuran *minibatch* (batch_size)                                                                          | 512                                                                                                               | 2.048                                                                                                          |
| Jumlah *epoch* (n_epochs)                                                                                | 6                                                                                                                 | 4                                                                                                              |
| *Learning rate* (Adam)                                                                                   | 3·10⁻⁴                                                                                                            | 3·10⁻⁵                                                                                                         |
| Faktor diskon $\gamma$ | 0,99                                                                                                              | 0,995                                                                                                          |
| GAE $\lambda$           | 0,95                                                                                                              | 0,95                                                                                                           |
| Batas *clip* $\varepsilon$  | 0,2                                                                                                               | 0,1                                                                                                            |
| Koefisien entropi                                                                                        | 0,002                                                                                                             | 0                                                                                                              |
| Koefisien galat *critic*                                                                                 | 0,5                                                                                                               | 0,5                                                                                                            |
| Batas norma gradien                                                                                      | 0,5                                                                                                               | 0,5                                                                                                            |
| target_kl                                                                                                | 0,03                                                                                                              | 0,01                                                                                                           |
| $\log\sigma$ awal             | −0,7 ($\sigma \approx$ 0,50, ikut dilatih) | −2,8 ($\sigma \approx$ 0,06, dibekukan) |
| Normalisasi *reward*                                                                                     | Ya, dibatasi ±10                                                                                                  | Ya, dibatasi ±10                                                                                               |
| Total *timestep*                                                                                         | 4 juta                                                                                                            | 6 juta                                                                                                         |
| Waktu pelatihan (CPU)                                                                                    | ± 45 menit                                                                                                        | ± 90–100 menit                                                                                                |

Beberapa nilai pada Tabel 3.13 dipilih dengan alasan sebagai berikut:

a.  $\gamma$ = 0,99 dan 0,995. Cakrawala efektif *reward*, yaitu rentang waktu ke depan yang masih diperhitungkan agen, kira-kira $1/(1-\gamma)$ langkah. Nilai 0,99 berarti sekitar 2 s, cukup untuk keseimbangan karena akibat suatu aksi terlihat dalam 1–2 s. Nilai 0,995 berarti sekitar 4 s, karena bonus berhasil Misi 2 baru diterima 2–4 s setelah robot mendorong badannya naik.

b.  Data per putaran. Satu putaran adalah satu siklus pengumpulan data sebelum jaringan diperbarui. Misi 2 memakai putaran dua kali lebih besar karena *reward*-nya terutama muncul di akhir episode. Setiap putaran memuat sekitar 27 episode pendek, sehingga keuntungan (*advantage*) dapat diperkirakan lebih andal.

c.  *Learning rate*, *clip*, dan target_kl Misi 2 lebih kecil. Pada percobaan awal, PPO yang melanjutkan *policy* hasil peniruan dengan pembaruan biasa justru menurunkan tingkat keberhasilan, misalnya dari 78% menjadi 32%.

d.  Simpangan baku aksi. Pada Misi 1, $\sigma \approx 0{,}50$ (*noise* sekitar ±5 N·m) cukup besar untuk menemukan cara menyeimbangkan dari nol. Pada Misi 2, $\sigma \approx 0{,}06$ (*noise* sekitar ±0,6 N·m) dibekukan, karena memanjat sangat peka terhadap *noise* aksi.

e.  Normalisasi *reward*. *Reward* dibagi simpangan baku *return* berjalan, lalu dibatasi ±10, sehingga target *critic* tetap berorde satu walaupun *reward* Misi 2 bernilai +100 atau −50.

#### 3.3.4.6 Tahap pelatihan dan penerapan *policy*

Pelatihan dan penerapan *policy* dilakukan dalam enam tahap berurutan:

a.  Membuat dan menginisialisasi lingkungan simulasi.

b.  Melatih agen pada Misi 1 untuk mempelajari keseimbangan dan berjalan.

c.  Melanjutkan pelatihan pada Misi 2 untuk mempelajari pendakian anak tangga.

d.  Menyimpan *policy* hasil pelatihan dan mengekspor bobot aktor.

e.  Mengintegrasikan *policy* ke program C/C++.

f.  Menjalankan siklus kendali untuk mengolah data sensor menjadi observasi, menjalankan inferensi *policy*, lalu mengubah aksi menjadi perintah torsi motor.

Tahap a–d dijalankan di komputer, sedangkan tahap e–f dijalankan pada robot asli. Pada robot asli tidak ada proses pelatihan; yang dijalankan hanya *policy* yang sudah dilatih untuk menghasilkan aksi dari masukan sensor.

Tahap pertama dan kedua dijalankan dalam satu program pelatihan. Delapan lingkungan simulasi dibuat sebagai proses paralel, masing-masing dengan *seed* acak berbeda, lalu dibungkus normalisasi *reward*. Jaringan aktor dan *critic* diinisialisasi secara acak, kemudian dilatih dengan PPO menurut Algoritma 3.1.

|     | **Algoritma 3.1** Proses pelatihan PPO                                                                                                                                                                                                                 |
|-------|-----------------------------------------------------------------|
|     | ***Input***: lingkungan simulasi MuJoCo (Misi 1 atau Misi 2), konfigurasi PPO, total *timestep* $T$, bobot awal (opsional)                                        |
|     | ***Output***: *policy* hasil pelatihan (best_model.zip)                                                                                                                                                                                                |
| 1 | Buat 8 lingkungan simulasi paralel dengan *seed* berbeda                                                                                                                                                                                               |
| 2 | Bungkus lingkungan dengan normalisasi *reward* (batas ±10)                                                                                                                                                                                             |
| 3 | Inisialisasi jaringan aktor dan *critic* \[256, 128\] ELU; muat bobot awal bila ada                                                                                                                                                                    |
| 4 | *Reset* semua lingkungan dan ambil observasi awal $o$                                                                                                            |
| 5 | **while** jumlah langkah \< $T$ **do**                                                                                                                            |
| 6 |      **for** $t$ = 1 **to** n_steps **do**                                                                                                                            |
| 7 |           Aktor menghasilkan aksi $a \sim \mathcal{N}(\mu(o), \sigma^2)$ untuk 8 lingkungan                                                                                                                     |
| 8 |           Jalankan aksi selama 10 langkah fisika (20 ms); terima $o^{\prime}$ dan *reward* $r$ |
| 9 |           Simpan $(o, a, r, V(o), \log\pi(a \mid o))$ ke *buffer*; $o \leftarrow o^{\prime}$                                                    |
| 10 |           **if** episode selesai **then** catat hasilnya dan *reset* lingkungan itu **end if**                                                                                                                                                                   |
| 11 |      **end for**                                                                                                                                                                                                                                            |
| 12 |      Hitung *advantage* dan target nilai dengan GAE ($\gamma$, $\lambda$)                |
| 13 |      **for** *epoch* = 1 **to** n_epochs **do**                                                                                                                                                                                                             |
| 14 |           **for** setiap *minibatch* **do** perbarui aktor dan *critic* dengan Adam **end for**                                                                                                                                                                  |
| 15 |           **if** perkiraan KL \> 1,5 × target_kl **then** hentikan pembaruan putaran ini **end if**                                                                                                                                                              |
| 16 |      **end for**                                                                                                                                                                                                                                            |
| 17 |      Perbarui level kurikulum dan simpan model terbaik                                                                                                                                                                                                      |
| 18 | **end while**                                                                                                                                                                                                                                          |
| 19 | **return** best_model.zip                                                                                                                                                                                                                              |

Misi 1 dilatih dengan kurikulum enam level (Tabel 3.14). Bila sejak awal robot diberi perintah acak dan dorongan hingga 120 N, hampir setiap episode berakhir jatuh dan agen tidak pernah melihat contoh keberhasilan. Karena itu, kesulitan dinaikkan secara bertahap.

**Tabel 3.14 Kurikulum pelatihan Misi 1**

| **Level** | **Nama**       | **Perintah Gerak**                                                                 | **Dorongan**               |
|---------|------------|-----------------------------------|-----------------|
| 0         | Seimbang       | Selalu diam                                                                        | —                        |
| 1         | Maju-mundur    | 20% episode diam; maju 0,15–0,6 m/s; 30% mundur 0,15–0,4 m/s                     | —                        |
| 2         | Belok          | Seperti level 1 (maju ≤ 0,7 m/s, mundur ≤ 0,5 m/s); 60% disertai belok ≤ 1,0 rad/s | —                        |
| 3         | Dorongan 40 N  | Seperti level 2, 30% episode diam                                                  | 10–40 N pada 70% episode  |
| 4         | Dorongan 80 N  | Seperti level 3                                                                    | 20–80 N pada 70% episode  |
| 5         | Dorongan 120 N | Seperti level 3                                                                    | 30–120 N pada 70% episode |

Level naik bila tingkat keberhasilan 100 episode terakhir pada level aktif mencapai 80%, dengan sedikitnya 60 episode tercatat. Setiap level tetap berisi tugas level sebelumnya agar kemampuan yang sudah dipelajari tidak hilang. Model terbaik dipilih berdasarkan level tertinggi yang dicapai, lalu berdasarkan tingkat keberhasilannya.

*Policy* Misi 1 kemudian menjadi titik awal tahap ketiga, yaitu pelatihan Misi 2. Tahap ini tidak dapat memakai cara yang sama, karena menaiki anak tangga menuntut urutan gerakan yang tepat. Saat roda membentur dinding anak tangga, *arm* berayun sampai bersandar di *stopper*. Badan lalu harus condong sampai kemiringan tertentu, dan tepat saat itu kedua motor harus memberi torsi penuh. Eksplorasi acak di sekitar *policy* Misi 1 hampir tidak pernah menghasilkan urutan ini, sehingga *reward* berhasil hampir tidak pernah muncul. Karena itu, Misi 2 dilatih dalam tiga langkah.

Langkah pertama adalah transfer bobot, yaitu *policy* Misi 2 dimulai dari bobot Misi 1. Bobot lapisan pertama Misi 1 (256 × 19) disalin ke kolom 0–18 lapisan pertama Misi 2 (256 × 22), dan kolom untuk 3 masukan acuan diisi nol. Lapisan lain dan semua bias disalin utuh. Akibatnya, perilaku awal *policy* Misi 2 sama persis dengan Misi 1 (Gambar 3.13).

[Gambar 3.13 Transfer bobot jaringan Misi 1 (19 masukan) ke Misi 2 (22 masukan)]

Langkah kedua adalah menentukan kapan robot harus mendorong. Saat yang tepat itu dihitung dari fisika robot. Untuk anak tangga 13 cm, titik berat harus berada 0,87$d$ = 19,29 cm di depan poros roda ketika *arm* bersandar di *stopper* (−95°). Dengan Persamaan (3.4), kondisi ini tercapai pada kemiringan acuan $\theta_{\mathrm{ref}}$ = 20,7°. Torsi yang menahan badan pada kemiringan itu dihitung dengan Persamaan (3.8) dan bernilai 7,14 N·m per motor, dengan $M$ massa total robot dan $g$ percepatan gravitasi.

$$\tau_{\mathrm{tahan}} = \frac{M\,g\,x_G}{2 \cdot 3} \tag{3.8}$$

Dari perhitungan ini disusun pengendali aturan yang berperan sebagai guru (Algoritma 3.2). Guru memakai *policy* Misi 1 untuk berjalan dan menyeimbangkan, serta aturan untuk condong dan mendorong. Pada kondisi pelatihan, guru berhasil pada 95,6% episode.

|     | **Algoritma 3.2** Guru: aturan memanjat per langkah                                                                                                                                                                                                                                                                                                                                                                                                                  |
|-------|-----------------------------------------------------------------|
|     | ***Input***: kemiringan badan $\theta$, laju condong $q$, sudut *arm* $\varphi$, tinggi anak tangga $h$, fase saat ini |
|     | ***Output***: aksi kedua motor $a$                                                                                                                                                                                                                                                                                                                                             |
| 1 | $d \leftarrow \sqrt{2rh - h^2}$; $x_G \leftarrow x_G(\theta, \varphi)$                                                                                                                                                                                                                                                                                      |
| 2 | **if** fase = jalan **and** $\varphi < -35^\circ$ **then** fase ← condong **end if**                                                                                                                                                                                                                                                                                                               |
| 3 | **if** fase = condong **then**                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| 4 |      $\tau \leftarrow \tau_{\mathrm{tahan}}(\theta, \varphi) + 4\,(q - 16^\circ/\mathrm{s})$, dibatasi 1–10 N·m                                                                                                                                                                                                                                                                                                                                                          |
| 5 |      **if** *arm* bersandar ≥ 0,2 s **and** $x_G/d + 0{,}006\,(q - 16^\circ/\mathrm{s}) \geq 0{,}87$ **then** fase ← dorong                                                                                                                                                                                                                                                                                                                 |
| 6 |      **else return** $a = \tau/10$ **end if**                                                                                                                                                                                                                                                                                                                                                   |
| 7 | **end if**                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| 8 | **if** fase = dorong **then**                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| 9 |      **if** titik berat sudah turun 0,1$d$ dari puncaknya **and** $x_G \leq 0{,}5d$ **then** fase ← seimbang                                                                                                                                                                                                 |
| 10 |      **else return** $a = 1$ (torsi penuh 10 N·m) **end if**                                                                                                                                                                                                                                                                                                                                          |
| 11 | **end if**                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| 12 | **return** aksi *policy* Misi 1 (fase jalan atau seimbang)                                                                                                                                                                                                                                                                                                                                                                                                           |

Langkah ketiga memakai guru tersebut untuk melatih *policy* Misi 2 menurut Algoritma 3.3 dalam dua tahap:

a.  Tahap A, peniruan dengan DAgger (*Dataset Aggregation*). *Policy* meniru guru. Setelah putaran pertama, *policy* yang menggerakkan robot, sedangkan guru memberi label aksi yang benar untuk setiap keadaan yang dialami *policy*, termasuk keadaan yang salah. Selama tahap ini, tiga masukan acuan (tertahan, galat kemiringan terhadap $\theta_{\mathrm{ref}}$, dan saat mendorong) dipudarkan dengan faktor $\alpha$ = 1 → 0,5 → 0,25 → 0 setiap kali *policy* berhasil ≥ 85%. Pada akhir tahap A, *policy* bekerja tanpa acuan dengan keberhasilan 97,5%.

b.  Tahap B, PPO episode pendek pada kondisi berat. Pada kondisi berat, keberhasilan *policy* hasil peniruan turun menjadi 63–64%. *Policy* kemudian dilatih dengan PPO (Algoritma 3.1) pada episode 6 s yang dimulai dari keadaan terekam sesaat sebelum dan saat roda tertahan anak tangga, sehingga bagian tersulit lebih sering dilatih. Simpangan baku aksi dibekukan pada $\sigma \approx 0{,}06$, dan *critic* dilatih lebih dahulu selama 150.000 langkah dengan aktor dibekukan, karena *critic* belum mengenal *reward* Misi 2.

|     | **Algoritma 3.3** Pelatihan Misi 2                                                                                                                                                                                                       |
|-------|-----------------------------------------------------------------|
|     | ***Input***: *policy* Misi 1, guru (Algoritma 3.2), konfigurasi kondisi normal dan kondisi berat                                                                                                                                         |
|     | ***Output***: *policy* Misi 2                                                                                                                                                                                                            |
| 1 | Salin bobot *policy* Misi 1 ke *policy* Misi 2; kolom 3 masukan acuan diisi nol                                                                                                                                                          |
| 2 | $D \leftarrow$ 160 episode dengan guru sebagai penggerak ($\alpha$ = 1)        |
| 3 | Latih aktor meniru aksi guru pada $D$ (30 *epoch*)                                                                                                  |
| 4 | **for** $\alpha$ **in** \[1; 0,5; 0,25; 0\] **do**                                                                                                      |
| 5 |      **repeat**                                                                                                                                                                                                                               |
| 6 |           Jalankan 80 episode dengan *policy* sebagai penggerak; guru memberi label aksi                                                                                                                                                           |
| 7 |           $s \leftarrow$ tingkat keberhasilan *policy*                                                                                                                   |
| 8 |           Gabungkan data baru ke $D$; latih ulang aktor pada seluruh $D$ |
| 9 |      **until** $s \geq 0{,}85$ **or** sudah 6 putaran                                                                                                                 |
| 10 | **end for**                                                                                                                                                                                                                              |
| 11 | Rekam keadaan saat roda mulai tertahan dari 600 episode pada kondisi berat                                                                                                                                                               |
| 12 | Bekukan $\sigma \approx 0{,}06$; bekukan aktor selama 150.000 langkah pertama                                                                                            |
| 13 | Jalankan Algoritma 3.1 selama 6 juta langkah dengan episode 6 s dari keadaan terekam                                                                                                                                                     |
| 14 | **return** *policy* Misi 2                                                                                                                                                                                                               |

Setelah pelatihan selesai, tahap keempat menyimpan hasilnya sebagai berkas best_model.zip untuk setiap misi. Berkas ini berisi bobot aktor, *critic*, dan pengaturan pelatihan dalam format Stable-Baselines3. Robot hanya membutuhkan aktor, sehingga bobot aktor ($W_1, b_1, W_2, b_2, W_3, b_3$) diekspor sekali ke berkas biner float32 dengan urutan tetap. Untuk Misi 2, ukurannya 22 → 256 → 128 → 2, atau 39.042 bilangan (sekitar 156 kB). *Critic*, $\log\sigma$, dan statistik normalisasi *reward* tidak diekspor karena tidak dipakai saat penerapan.

Pada tahap kelima, bobot aktor tersebut dimuat oleh program C/C++. Program ini lalu menjalankan siklus kendali 50 Hz sebagai tahap keenam. Operator memilih *policy* yang dipakai, yaitu *policy* Misi 1 untuk berdiri dan berjalan di lantai datar atau *policy* Misi 2 untuk menaiki anak tangga, lalu memberikan perintah gerak. Setiap 20 ms, program menjalankan langkah-langkah pada Algoritma 3.4 berikut:

a.  Membaca sensor. Program mengambil pesan terbaru dari bus CAN, yaitu kuaternion orientasi dan kecepatan sudut dari IMU, kecepatan rotor kedua motor, serta sudut kedua *arm* dari Nucleo.

b.  Menyusun observasi. Data sensor diolah dengan aturan yang sama persis dengan simulasi: vektor arah atas dan arah hadap dihitung dari kuaternion, sudut *arm* diperoleh dari sudut *encoder* dibagi 10/3, kecepatan *arm* dari selisih sudut *arm* dibagi 20 ms, kecepatan roda dari Persamaan (3.3), dan $x_G$ dari Persamaan (3.4). Setiap besaran dikali skalanya dan dibatasi ke rentang \[−5, 5\]. Untuk *policy* Misi 2, tiga masukan acuan diisi nol.

c.  Inferensi *policy*. Aktor dihitung sebagai $h_1 = \mathrm{ELU}(W_1 o + b_1)$, $h_2 = \mathrm{ELU}(W_2 h_1 + b_2)$, dan $\mu = W_3 h_2 + b_3$. Aksi yang dipakai adalah $\mu$ tanpa *noise* acak.

d.  Mengirim torsi. Aksi dibatasi ke rentang \[−1, 1\], dikali 10 N·m, lalu dikirim ke motor kanan dan kiri melalui bus CAN. Aksi ini juga disimpan sebagai aksi sebelumnya untuk siklus berikutnya.

Sebagai pengamanan, torsi dinolkan bila kemiringan badan melebihi batas jatuh (75°) atau bila data sensor tidak diterima lebih dari lima siklus (100 ms).

|     | **Algoritma 3.4** Penerapan *policy* PPO pada robot asli                                                                                                                                                                                                                   |
|-------|-----------------------------------------------------------------|
|     | ***Input***: bobot aktor hasil ekspor, koefisien $x_G$, skala observasi, perintah operator                                                                                              |
|     | ***Output***: perintah torsi motor kanan dan kiri setiap 20 ms                                                                                                                                                                                                             |
| 1 | Muat bobot aktor sesuai *policy* yang dipilih operator                                                                                                                                                                                                                     |
| 2 | Buka koneksi bus CAN melalui CANable; aktifkan mode torsi kedua motor                                                                                                                                                                                                      |
| 3 | $a^{\prime} \leftarrow (0, 0)$; $\psi_{\mathrm{acuan}} \leftarrow$ arah hadap awal dari IMU                                                                |
| 4 | **while** sistem kendali aktif **do**                                                                                                                                                                                                                                      |
| 5 |      Tunggu awal periode 20 ms berikutnya                                                                                                                                                                                                                                       |
| 6 |      Baca IMU (kuaternion, giroskop), kecepatan rotor kedua motor, dan sudut *arm* dari bus CAN                                                                                                                                                                                 |
| 7 |      Hitung vektor arah atas, arah hadap, sudut dan kecepatan *arm*, kecepatan roda, dan $x_G$                                                                                               |
| 8 |      Perbarui $\psi_{\mathrm{acuan}}$ dengan perintah laju belok; hitung galat arah hadap                                                                                                                       |
| 9 |      Susun $o$ (19 besaran, ditambah 3 nol untuk Misi 2); kalikan skala; batasi ke \[−5, 5\]                                                                                              |
| 10 |      $h_1 \leftarrow \mathrm{ELU}(W_1 o + b_1)$; $h_2 \leftarrow \mathrm{ELU}(W_2 h_1 + b_2)$; $\mu \leftarrow W_3 h_2 + b_3$ |
| 11 |      $a \leftarrow \mathrm{clip}(\mu, -1, 1)$; $\tau \leftarrow 10a$ N·m                                                                                      |
| 12 |      **if** kemiringan \> 75° **or** data sensor terlambat \> 100 ms **then** $\tau \leftarrow 0$ **end if**                                                                                               |
| 13 |      Kirim $\tau$ kanan dan kiri ke motor melalui bus CAN; $a^{\prime} \leftarrow a$                                          |
| 14 | **end while**                                                                                                                                                                                                                                                              |
| 15 | Kirim $\tau = 0$ ke kedua motor dan tutup koneksi CAN                                                                                                                                        |

### 3.3.5 Verifikasi Fungsionalitas Alat

a.  \[S\] Validasi model sebelum pelatihan: posisi CoM, rasio torsi diferensial, dan perilaku *stopper*, masing-masing dibandingkan dengan nilai perhitungan.

### 3.3.6 Pengujian

a.  \[W\] Rancangan uji coba: skenario (variasi massa, *seed*) dan jumlah percobaan tiap skenario.

b.  \[W\] Teknik pengumpulan data: besaran apa saja yang direkam, pada frekuensi berapa, dan dalam format apa.

### 3.3.7 Analisis dan Evaluasi

a.  \[W\] Teknik analisis data: persentase keberhasilan, rata-rata dan simpangan baku antar-*seed*, grafik respons terhadap waktu.

b.  \[W\] Cara penafsiran: kriteria "berhasil" dan batas kemiringan yang dianggap aman.

c.  \[W\] Cara penyimpulan: bagaimana hasil tiap skenario dibandingkan untuk menjawab rumusan masalah.

## 3.4 Jadwal Pelaksanaan

<mark>\[W, khusus proposal\]</mark>

a.  Tabel kegiatan per bulan: penyusunan proposal, pelaksanaan, ujian skripsi, dan publikasi.

## 3.5 Rancangan Anggaran

<mark>\[O, khusus proposal\]</mark>

a.  Rincian biaya per komponen. Karena penelitian Anda simulasi, bagian ini bisa dilewati kecuali robot fisik ikut dibangun.

# DAFTAR PUSTAKA

ams AG. (2018). *AS5600: 12-bit programmable contactless potentiometer* (Datasheet v1-06). https://www.infineon.com/assets/row/public/documents/24/49/infineon-as5600-datasheet-en.pdf

Arulkumaran, K., Deisenroth, M. P., Brundage, M., & Bharath, A. A. (2017). Deep reinforcement learning: A brief survey. *IEEE Signal Processing Magazine, 34*(6), 26–38. https://doi.org/10.1109/MSP.2017.2743240

Chamorro, S., Klemm, V., de la Iglesia Valls, M., Pal, C., & Siegwart, R. (2024). Reinforcement learning for blind stair climbing with legged and wheeled-legged robots. Dalam *2024 IEEE International Conference on Robotics and Automation (ICRA)*. IEEE. https://doi.org/10.1109/ICRA57147.2024.10610069

Chan, R. P. M., Stol, K. A., & Halkyard, C. R. (2013). Review of modelling and control of two-wheeled robots. *Annual Reviews in Control, 37*(1), 89–103. https://doi.org/10.1016/j.arcontrol.2013.03.004

Collins, J., Chand, S., Vanderkop, A., & Howard, D. (2021). A review of physics simulators for robotic applications. *IEEE Access, 9*, 51416–51431. https://doi.org/10.1109/ACCESS.2021.3068769

Direct Drive Tech. (t.t.). *M1502E_111 direct drive motor: Technical specifications*. Diakses 18 Desember 2026, dari https://aifitlab.com/products/direct-drive-tech-m1502e_111-directdrive-motor

Erez, T., Tassa, Y., & Todorov, E. (2015). Simulation tools for model-based robotics: Comparison of Bullet, Havok, MuJoCo, ODE and PhysX. Dalam *2015 IEEE International Conference on Robotics and Automation (ICRA)* (hlm. 4397–4404). IEEE. https://doi.org/10.1109/ICRA.2015.7139807

Google DeepMind. (t.t.). *MuJoCo documentation: Overview*. Diakses 18 Desember 2026, dari https://mujoco.readthedocs.io/en/latest/overview.html

Grasser, F., D'Arrigo, A., Colombi, S., & Rufer, A. C. (2002). JOE: A mobile, inverted pendulum. *IEEE Transactions on Industrial Electronics, 49*(1), 107–114. https://doi.org/10.1109/41.982254

Haarnoja, T., Zhou, A., Abbeel, P., & Levine, S. (2018). Soft actor-critic: Off-policy maximum entropy deep reinforcement learning with a stochastic actor. Dalam *Proceedings of the 35th International Conference on Machine Learning* (Vol. 80, hlm. 1861–1870). PMLR.

Hibbeler, R. C. (2016a). *Engineering mechanics: Dynamics* (Ed. ke-14). Pearson.

Hibbeler, R. C. (2016b). *Engineering mechanics: Statics* (Ed. ke-14). Pearson.

Hwangbo, J., Lee, J., Dosovitskiy, A., Bellicoso, D., Tsounis, V., Koltun, V., & Hutter, M. (2019). Learning agile and dynamic motor skills for legged robots. *Science Robotics, 4*(26), Artikel eaau5872. https://doi.org/10.1126/scirobotics.aau5872

International Organization for Standardization. (2015). *Road vehicles — Controller area network (CAN) — Part 1: Data link layer and physical signalling* (ISO Standard No. 11898-1:2015). https://www.iso.org/standard/63648.html

Kajita, S., Kanehiro, F., Kaneko, K., Yokoi, K., & Hirukawa, H. (2001). The 3D linear inverted pendulum mode: A simple modeling for a biped walking pattern generation. Dalam *Proceedings of the 2001 IEEE/RSJ International Conference on Intelligent Robots and Systems* (Vol. 1, hlm. 239–246). IEEE. https://doi.org/10.1109/IROS.2001.973365

Kingma, D. P., & Ba, J. (2015). Adam: A method for stochastic optimization. *3rd International Conference on Learning Representations (ICLR 2015)*. https://doi.org/10.48550/arXiv.1412.6980

Li, R., Wang, H., Li, Q., Han, Z., Chu, Y., Ye, L., Xie, W., & Liao, W. (2025). *CTBC: Contact-triggered blind climbing for wheeled bipedal robots with instruction learning and reinforcement learning* (arXiv:2509.02986). arXiv. https://doi.org/10.48550/arXiv.2509.02986

LP-RESEARCH Inc. (t.t.). *LPMS-CU2: Wired miniature motion sensor/IMU/AHRS with CAN bus and USB connectivity* \[Brosur produk\]. Diakses 18 Desember 2026, dari https://pdf.medicalexpo.com/pdf/lp-research-inc/lpms-cu2/126115-211807.html

Microchip Technology Inc. (2016). *MCP2551 high-speed CAN transceiver* (DS20001667G) \[Datasheet\]. https://www.microchip.com/en-us/product/mcp2551

Mnih, V., Kavukcuoglu, K., Silver, D., Rusu, A. A., Veness, J., Bellemare, M. G., Graves, A., Riedmiller, M., Fidjeland, A. K., Ostrovski, G., Petersen, S., Beattie, C., Sadik, A., Antonoglou, I., King, H., Kumaran, D., Wierstra, D., Legg, S., & Hassabis, D. (2015). Human-level control through deep reinforcement learning. *Nature, 518*(7540), 529–533. https://doi.org/10.1038/nature14236

Openlight Labs. (t.t.). *CANable: An open-source USB to CAN adapter*. Diakses 18 Desember 2026, dari https://canable.io/

Paszke, A., Gross, S., Massa, F., Lerer, A., Bradbury, J., Chanan, G., Killeen, T., Lin, Z., Gimelshein, N., Antiga, L., Desmaison, A., Köpf, A., Yang, E., DeVito, Z., Raison, M., Tejani, A., Chilamkurthy, S., Steiner, B., Fang, L., ... Chintala, S. (2019). PyTorch: An imperative style, high-performance deep learning library. Dalam *Advances in Neural Information Processing Systems 32* (hlm. 8024–8035). Curran Associates.

Peng, X. B., Andrychowicz, M., Zaremba, W., & Abbeel, P. (2018). Sim-to-real transfer of robotic control with dynamics randomization. Dalam *2018 IEEE International Conference on Robotics and Automation (ICRA)* (hlm. 3803–3810). IEEE. https://doi.org/10.1109/ICRA.2018.8460528

Raffin, A., Hill, A., Gleave, A., Kanervisto, A., Ernestus, M., & Dormann, N. (2021). Stable-Baselines3: Reliable reinforcement learning implementations. *Journal of Machine Learning Research, 22*(268), 1–8. http://jmlr.org/papers/v22/20-1364.html

Rudin, N., Hoeller, D., Reist, P., & Hutter, M. (2022). Learning to walk in minutes using massively parallel deep reinforcement learning. Dalam *Proceedings of the 5th Conference on Robot Learning* (Vol. 164, hlm. 91–100). PMLR.

Schulman, J., Moritz, P., Levine, S., Jordan, M., & Abbeel, P. (2016). High-dimensional continuous control using generalized advantage estimation. *4th International Conference on Learning Representations (ICLR 2016)*. https://doi.org/10.48550/arXiv.1506.02438

Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017). *Proximal policy optimization algorithms* (arXiv:1707.06347). arXiv. https://doi.org/10.48550/arXiv.1707.06347

Seo, T., Ryu, S., Won, J. H., Kim, Y., & Kim, H. S. (2023). Stair-climbing robots: A review on mechanism, sensing, and performance evaluation. *IEEE Access, 11*, 60539–60561. https://doi.org/10.1109/ACCESS.2023.3286871

STMicroelectronics. (2025). *UM1724 user manual: STM32 Nucleo-64 boards (MB1136)* (Rev. 17). https://www.st.com/en/evaluation-tools/nucleo-f446re.html

Sutton, R. S., & Barto, A. G. (2018). *Reinforcement learning: An introduction* (Ed. ke-2). MIT Press.

Takaki, T., Aoyama, T., & Ishii, I. (2013). Development of inverted pendulum robot capable of climbing stairs using planetary wheel mechanism. Dalam *2013 IEEE International Conference on Robotics and Automation* (hlm. 5618–5624). IEEE. https://doi.org/10.1109/ICRA.2013.6631384

Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017). Domain randomization for transferring deep neural networks from simulation to the real world. Dalam *2017 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)* (hlm. 23–30). IEEE. https://doi.org/10.1109/IROS.2017.8202133

Todorov, E., Erez, T., & Tassa, Y. (2012). MuJoCo: A physics engine for model-based control. Dalam *2012 IEEE/RSJ International Conference on Intelligent Robots and Systems* (hlm. 5026–5033). IEEE. https://doi.org/10.1109/IROS.2012.6386109

Towers, M., Kwiatkowski, A., Terry, J., Balis, J. U., De Cola, G., Deleu, T., Goulão, M., Kallinteris, A., Krimmel, M., KG, A., Perez-Vicente, R., Pierré, A., Schulhoff, S., Tai, J. J., Tan, H., & Younis, O. G. (2024). *Gymnasium: A standard interface for reinforcement learning environments* (arXiv:2407.17032). arXiv. https://doi.org/10.48550/arXiv.2407.17032

Uicker, J. J., Jr., Pennock, G. R., & Shigley, J. E. (2017). *Theory of machines and mechanisms* (Ed. ke-5). Oxford University Press.

Wardana, A. A., Takaki, T., Aoyama, T., & Ishii, I. (2019). Dynamic modeling and step-climbing analysis of a two-wheeled stair-climbing inverted pendulum robot. *Advanced Robotics, 34*(5), 313–327. https://doi.org/10.1080/01691864.2019.1704868

Wardana, A. A., Takaki, T., Jiang, M., & Ishii, I. (2020). Development of a single-wheeled inverted pendulum robot capable of climbing stairs. *Advanced Robotics, 34*(10), 674–688. https://doi.org/10.1080/01691864.2020.1749927

Zhang, H., & Mohamad Nor, N. (2025). Control strategies for two-wheeled self-balancing robotic systems: A comprehensive review. *Robotics, 14*(8), Artikel 101. https://doi.org/10.3390/robotics14080101
