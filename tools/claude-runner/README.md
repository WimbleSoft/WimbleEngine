# Claude iş çalıştırıcısı

Claude `.claude-runner\inbox` klasörüne iş dosyası bırakır, bu betik işleri sırayla `claude -p` ile çalıştırır.

## Kurulum

Fatih bir kez kendi PowerShell penceresinde çalıştırır. Çalıştırıcı hemen başlar, sonra da her Windows oturumu açılışında arka planda kendiliğinden başlar.

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Install-Runner.ps1"
```

Anahtar `%LOCALAPPDATA%\WimbleEngine\claude-runner.key` dosyasında Windows kullanıcı şifrelemesiyle (DPAPI) saklanır. Başka bir Windows kullanıcısı açamaz, aynı kullanıcıyla çalışan programlar açabilir. Anahtarı değiştirmek için kurulumu yeniden çalıştır, kaldırmak için sonuna `-Remove` ekle.

Arka planda başlayamazsa nedeni `.claude-runner\background-error.txt` dosyasına yazılır.

## Elle başlatma

`ANTHROPIC_API_KEY`'in tanımlı olduğu bir PowerShell penceresinde:

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Start-Runner.ps1"
```

Betik başlarken `claude auth status` ile CLI'ın API anahtarını kullandığını doğrular. Masaüstü uygulamasının içinden başlatılırsa CLI abonelik oturumunu kullanır, bu yüzden betik orada çalışmayı reddeder.

Elle başlatılınca pencere açık kaldığı sürece çalışır, Ctrl+C ile durur. `-TotalBudgetUsd` son 31 günün toplam sınırını (varsayılan 200), `-MaxJobBudgetUsd` tek işin sınırını (varsayılan 10) değiştirir.

## İş dosyası

`.claude-runner\inbox\<kimlik>.json`, UTF-8. Kimlik küçük harf, rakam ve tireden oluşur, bir kez kullanılır. İşler ada göre sıralanır.

```json
{
  "prompt": "Yapılacak iş",
  "maxBudgetUsd": 1.5,
  "mode": "read",
  "model": "sonnet",
  "timeoutMinutes": 60
}
```

| Alan | Açıklama |
|---|---|
| `prompt` | Zorunlu. |
| `maxBudgetUsd` | Zorunlu. |
| `mode` | `read` (varsayılan) yalnızca okur. `edit` depodaki dosyaları da değiştirir. İkisi de kabuk komutu çalıştıramaz. |
| `model` | İsteğe bağlı. |
| `effort` | İsteğe bağlı: `low`, `medium`, `high`, `xhigh`, `max`. Yazılmazsa modelin varsayılanı geçerli, bu modele göre değişir. |
| `ultracode` | İsteğe bağlı, `true` ise iş alt ajan ve Workflow kullanır. `effort` yazılmazsa `max` olur. |
| `timeoutMinutes` | İsteğe bağlı, varsayılan 60. |

Başka alan içeren iş reddedilir.

### UltraCode

Fatih 27 Aralık 2026'da işlerin alt ajan açmasına, max efora ve UltraCode'a izin verdi.

- Alt ajanlar da işin sınırları içinde kalır: kabuk açamazlar, `read` işinde dosya değiştiremezler, harcamaları `maxBudgetUsd`'den düşer.
- Bir Workflow'da aynı anda en çok 3 ajan çalışır. Tek tek açılan ajanlarda bu yalnızca talimat, CLI zorlamaz. Ajanlar kendi alt ajanlarını açamaz.
- Worktree kapalı, bütün ajanlar aynı klasörde çalışır. Aynı anda düzenleyen ajanlara ayrı dosyalar ver.
- Bütçe dolunca CLI çalışan ajanları durdurur. İş yarım kalır, o ana kadarki dosya değişiklikleri kalır. Yolda olan istekler yüzünden sınır birkaç dolar aşılabilir.
- 1. aşamadaki 26 inceleme ajanı API fiyatıyla ajan başına ortalama 8 $ tuttu (1-18 $). Tek ajan bir işin 10 $'lık sınırını doldurabilir. Ajan sayısını ve her birinin kapsamını iş metninde sınırla.
- Uzun sürer, `timeoutMinutes` değerini yüksek tut. Süre dolarsa sonuç kaybolur ve harcama tam bütçe sayılır.

## Sonuç

- `.claude-runner\results\<kimlik>.json`: `state` (`done`, `failed`, `rejected`), `result`, `costUsd`, `error`. UltraCode işinde `result` yalnızca son yanıttır, öncekiler `earlierResults` içinde.
- `.claude-runner\status.json`: çalıştırıcının durumu. En geç 30 saniyede bir yenilenir; `updatedAt` eskiyse çalıştırıcı kapanmıştır.

`costUsd` CLI'ın tahminidir ve bütçe sınırı az miktarda aşılabilir. Gerçek harcama Console'da görünür. Maliyeti okunamayan ya da çöken iş ve yarım kalan UltraCode işi, toplam sınırdan en az tam bütçesiyle düşülür.

31 günlük harcama `.claude-runner\spend.json` dosyasında tutulur. Anahtar kuyruğa, sonuçlara ya da depoya yazılmaz.

## Test

Sahte bir CLI kullanır, API'ye bağlanmaz:

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Test-Runner.ps1"
```
