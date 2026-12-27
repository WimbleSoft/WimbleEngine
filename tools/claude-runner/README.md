# Claude iş çalıştırıcısı

Claude `.claude-runner\inbox` klasörüne iş dosyası bırakır, bu betik işleri sırayla `claude -p` ile çalıştırır.

## Başlatma

Betiği Fatih, `ANTHROPIC_API_KEY`'i tanımladığı PowerShell penceresinde başlatır. Claude başlatmaz.

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Start-Runner.ps1"
```

Betik başlarken `claude auth status` ile CLI'ın API anahtarını kullandığını doğrular. Masaüstü uygulamasının içinden başlatılırsa CLI abonelik oturumunu kullanır, bu yüzden betik orada çalışmayı reddeder.

Pencere açık kaldığı sürece çalışır, Ctrl+C ile durur. `-TotalBudgetUsd` bir başlatmanın toplam sınırını (varsayılan 20), `-MaxJobBudgetUsd` tek işin sınırını (varsayılan 10) değiştirir.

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
| `timeoutMinutes` | İsteğe bağlı, varsayılan 60. |

Başka alan içeren iş reddedilir.

## Sonuç

- `.claude-runner\results\<kimlik>.json`: `state` (`done`, `failed`, `rejected`), `result`, `costUsd`, `error`.
- `.claude-runner\status.json`: çalıştırıcının durumu. Çalışırken birkaç saniyede bir yenilenir; `updatedAt` eskiyse çalıştırıcı kapanmıştır.

`costUsd` CLI'ın tahminidir ve bütçe sınırı az miktarda aşılabilir. Gerçek harcama Console'da görünür. Maliyeti okunamayan iş, toplam sınırdan tam bütçesiyle düşülür.

Anahtar hiçbir dosyaya yazılmaz, yalnızca pencerenin ortamından `claude` sürecine geçer.

## Test

Sahte bir CLI kullanır, API'ye bağlanmaz:

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Test-Runner.ps1"
```
