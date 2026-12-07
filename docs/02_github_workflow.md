# 🕷️ ROSpider: GitHub ile Birlikte Çalışma

Bu rehber, projede iki kişi aynı anda çalışırken git ve GitHub'ı nasıl kullandığımızı anlatır.

Repo: **https://github.com/seliimaydin/ROSpiderV02**

---

## Temel kurallar

1. **`main` her zaman çalışır durumda olmalı.** `main`'deki kod derlenir ve simülasyon açılır.
2. **Kimse doğrudan `main`'e push'lamaz.** Her iş ayrı bir dalda (branch) yapılır ve Pull Request (PR) ile `main`'e alınır.
3. **Commit mesajları ve PR başlıkları İngilizce yazılır** (aşağıdaki "Commit mesajları" bölümüne bakın).
4. **Herkes yalnızca kendi CSV sonuç dosyasını commit'ler** (`algoritma_karsilastirma_<kullanıcı>.csv`, ayrıntılar [01_running_simulation.md](01_running_simulation.md) içinde).

---

## İlk kurulum (bir kez)

```bash
git clone https://github.com/seliimaydin/ROSpiderV02.git
cd ROSpiderV02
git config user.name  "GitHub kullanıcı adınız"
git config user.email "GitHub'a kayıtlı e-postanız"
```

Push yapabilmek için repo sahibinin sizi GitHub'da **Settings → Collaborators** kısmından eklemiş olması gerekir.

### Repo sahibi için: `main`'i koruma altına alma

GitHub'da **Settings → Branches → Add branch ruleset** (veya *Add rule*) yolunu izleyin:

* Hedef dal: `main`
* **Require a pull request before merging** seçeneğini açın.
* Onay şartını 0 bırakabilirsiniz. Amaç, yanlışlıkla doğrudan `main`'e push yapılmasını engellemek.

---

## Günlük çalışma akışı

### 1. `main`'i güncelleyin ve yeni dal açın

```bash
git switch main
git pull
git switch -c feat/dlite-replanning
```

**Dal adları** işin türüyle başlar, devamı kısa ve İngilizce olur:

| Önek | Ne için | Örnek |
|---|---|---|
| `feat/` | Yeni özellik | `feat/rrt-path-smoothing` |
| `fix/` | Hata düzeltme | `fix/walker-leg-offset` |
| `docs/` | Doküman | `docs/update-setup-guide` |
| `exp/` | Deneme sonuçları, CSV güncellemesi | `exp/astar-maze-trials` |
| `chore/` | Bakım, ayar, temizlik | `chore/update-gitignore` |

### 2. Çalışın ve commit atın

```bash
git status                      # neler değişti?
git add src/hexapod_controller/dlite_planner.py
git commit -m "feat(planners): replan D* Lite path when new obstacles appear"
```

* `git add .` yerine dosyaları tek tek eklemeyi tercih edin. Böylece istemediğiniz dosyalar (başkasının CSV'si, deneme dosyaları) commit'e girmez.
* Küçük ve anlamlı commit'ler atın. "Her şeyi tek commit'te" toplamayın.

### 3. Dalı GitHub'a gönderin

```bash
git push -u origin feat/dlite-replanning
```

`-u` yalnızca ilk push'ta gerekir. Sonraki push'larda `git push` yeterlidir.

### 4. Pull Request açın

1. GitHub'da repo sayfasına gidin. Üstte çıkan **"Compare & pull request"** düğmesine tıklayın.
2. **Başlık:** Commit mesajı formatında İngilizce yazın. Bu başlık, merge sonrası `main`'deki commit mesajı olur.
3. **Açıklama:** Ne değişti, nasıl test edildi? Kısa yazın.
4. Diğer kişiyi **Reviewer** olarak ekleyin.

### 5. Gözden geçirme

Diğer kişi PR'a bakar. Gerekirse dalı kendi bilgisayarına alıp dener:

```bash
git fetch
git switch feat/dlite-replanning
colcon build --symlink-install && source install/setup.bash
```

Sorun yoksa yoruma "derledim, çalıştı" yazması yeterli. Düzeltme gerekiyorsa PR sahibi aynı dalda yeni commit atıp push'lar. Bu commit'ler PR'a otomatik eklenir.

### 6. Merge ve temizlik

1. GitHub'da PR sayfasında **"Squash and merge"** seçin. Dal içindeki tüm commit'ler `main`'de tek bir commit olur, böylece geçmiş temiz kalır.
2. **"Delete branch"** ile GitHub'daki dalı silin.
3. Kendi bilgisayarınızda:

```bash
git switch main
git pull
git branch -D feat/dlite-replanning
```

> Squash and merge sonrası git, dalın birleştiğini anlamaz. Bu yüzden `-d` yerine `-D` kullanılır.

---

## Dalınızı güncel tutma

Siz çalışırken diğer kişinin PR'ı `main`'e girdiyse, dalınızı güncelleyin:

```bash
git fetch
git merge origin/main
```

Çakışma yoksa işlem biter. Çakışma varsa aşağıdaki bölüme bakın.

---

## Çakışma (conflict) çözme

Çakışma, iki kişinin aynı dosyanın aynı satırlarını değiştirmesiyle olur. Git dosyaya şu işaretleri koyar:

```
<<<<<<< HEAD
sizin değişikliğiniz
=======
diğer kişinin değişikliği
>>>>>>> origin/main
```

1. `git status` ile çakışan dosyaları görün.
2. Dosyayı açın, doğru hâli bırakın ve işaret satırlarını silin. VS Code bu dosyalarda **Accept Current / Accept Incoming / Accept Both** düğmeleri gösterir.
3. Kaydedin, ardından:

```bash
git add <dosya>
git commit            # git hazır bir merge mesajı önerir
git push
```

Emin değilseniz `git merge --abort` komutuyla işlemi iptal edip diğer kişiye sorun.

---

## Commit mesajları

[Conventional Commits](https://www.conventionalcommits.org/) formatını kullanıyoruz:

```
<tür>(<kapsam>): <ne yapıldı, emir kipinde, küçük harfle>
```

| Tür | Ne zaman |
|---|---|
| `feat` | Yeni özellik |
| `fix` | Hata düzeltme |
| `docs` | Yalnızca doküman |
| `refactor` | Davranışı değiştirmeyen kod düzenlemesi |
| `build` | Kurulum, derleme, bağımlılık |
| `chore` | Bakım (gitignore, ayar dosyaları vb.) |
| `test` | Deneme/test ve sonuç verileri |

Örnekler:

```
feat(planners): add path smoothing to RRT*
fix(walker): correct tibia joint offset
docs: add GitHub workflow guide
test(planners): add A* maze trial results
```

* Mesaj İngilizce olmalı, ilk satır 72 karakteri geçmemeli.
* "Ne yaptım" yerine "ne yapıyor" diye yazın: `add ...`, `fix ...`, `update ...` (`added`, `fixes` değil).
* Gerekirse boş bir satırdan sonra madde madde ayrıntı ekleyin.

---

## Neleri commit'lemeyin

* `build/`, `install/`, `log/` klasörleri: Her kişi kendisi derler. Bu klasörler zaten `.gitignore` içinde.
* Başka bir kişinin CSV sonuç dosyası.
* Büyük video ve kayıt dosyaları (ör. `.mp4`, rosbag). GitHub 100 MB üzerindeki dosyaları reddeder, daha küçükleri de repo'yu şişirir. Bunları Drive gibi bir yerde paylaşın.

---

## 🛑 Hata giderme

| Belirti | Çözüm |
|---|---|
| `! [rejected] main -> main (protected branch)` | Doğrudan `main`'e push'lamaya çalıştınız. Yeni dal açıp oraya push'layın: `git switch -c feat/... && git push -u origin HEAD` |
| `! [rejected] ... (fetch first)` | GitHub'daki dalda sizde olmayan commit'ler var. Önce `git pull`, sonra tekrar `git push`. |
| Yanlışlıkla `main` üzerinde commit attım (henüz push'lamadım) | Commit'i yeni dala taşıyın: `git switch -c feat/...`, sonra `git switch main && git reset --hard origin/main` |
| `Please commit your changes or stash them` | Kaydedilmemiş değişiklikler var. Geçici olarak saklayın: `git stash`, işiniz bitince geri alın: `git stash pop` |
| Push'ta kullanıcı adı/şifre soruluyor | GitHub şifre kabul etmez. VS Code'un GitHub girişini kullanın ya da bir [Personal Access Token](https://github.com/settings/tokens) oluşturup şifre yerine onu girin. |
