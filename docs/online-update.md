# XCVario Online Firmware Update — Protocol Specification

Status: **Protocol version 1**, implemented in firmware (`main/driver/web_ota/OnlineUpdate*`) and in the WordPress plugin (`tools/wordpress/xcvario-update`).

## 1. Overview

An XCVario connects as a WiFi station to an access point with internet access. It asks the trusted home site **xcvario.com** which updates are available. The query covers the XCVario itself and every updatable peripheral attached to it, such as the CAN magnetometer *MagSens*. The XCVario downloads a chosen image over HTTPS and switches to it, or hands it on to the peripheral, only after the image's ECDSA signature has been verified.

The protocol is **component based** from version 1 on. A *component* is one independently updatable firmware: the XCVario main application (`xcvario_pure`) or a peripheral (`CanMagSens`). Installing an image into a peripheral over CAN is not specified yet (§5.2), but the query, offers, transition table and signing already cover peripherals. Supporting that later only needs firmware work, with no protocol change.

```
 Pilot            XCVario (update mode)               Home site (WordPress plugin)
   |  Check for  ->  |                                        |
   |                 |-- reboot into update mode              |
   |                 |-- WiFi STA connect (ota_ap/ota_pwd)    |
   |                 |-- POST /check  {device, fw, hw} ------>|  transition table lookup
   |                 |<----------------- {offers[]} ----------|
   |  <- offers      |                                        |
   |  select    ->   |                                        |
   |                 |-- GET offer.url (HTTPS) -------------->|  (or CDN / media library)
   |                 |   write to inactive OTA partition      |
   |                 |   verify sha256 + ECDSA signature      |
   |                 |   esp_ota_set_boot_partition           |
   |                 |-- reboot                               |
   |                 |-- (next STA session) POST /report ---->|  statistics
```

### 1.1 Device-side flow

1. Menu: *System → Software → Update Software → Update → Check online*. This is locked while `airborne` and needs an access point selected in the same menu.
2. The device sets `software_update` = *online check*, commits NVS, and reboots.
3. The device boots into **update mode**: the existing branch in `main/sensor.cpp` around the `software_update` check (`SW_UPDATE_ONLINE`). Only the display, rotary and WiFi STA are started. No sensor, CAN, BT or flight tasks run, which leaves enough heap for TLS (about 40 kB).
4. It connects to the station `ota_ap` / `ota_pwd` and waits for an IP (timeout 30 s, up to 5 reconnect attempts). Update mode runs its own plain station and does not use `WifiApSta`, because `WifiApSta` is built around the client link to a master XCVario.
5. It sends the `check` request (§3). The request lists the main component and every peripheral whose version is known. Update mode doesn't start the CAN bus, so the MagSens version is the last one it reported in normal operation (`$PMSV`, stored in NVS as `MAGS_REL`).
6. It shows the response: a message, or a list of up to 3 offers per component. The pilot selects one offer with the rotary or cancels.
7. It downloads the selected offer (§5) with a progress display, then verifies it (§6).
8. On success the image is installed. For the main component this means setting the boot partition and rebooting. For a peripheral it means the transfer described in §5.2. On any failure the device shows the reason, keeps the running firmware, and reboots back to normal operation.
9. A successful install stores a pending report in NVS, and the next update check sends it (§4.3). A failed download or verification is reported right away.

Update mode never runs in normal flight operation, and it exits by reboot only.

## 2. Transport

| Item | Value |
|---|---|
| Base URL | `https://xcvario.com/wp-json/xcvario/v1/` (compile-time constant `XCV_UPDATE_BASE_URL`) |
| Scheme | HTTPS only. HTTP is refused (`CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP` stays off) |
| Server auth | ESP-IDF certificate bundle (`esp_crt_bundle_attach`, `CONFIG_MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_CMN`) |
| Time | The device has no reliable time. The certificate validity check depends on `CONFIG_MBEDTLS_HAVE_TIME_DATE` (currently off, so dates are not checked). SNTP is not required |
| Request | `POST`, `Content-Type: application/json`, UTF-8 |
| Trusted host | Only `xcvario.com` and its subdomains are contacted for `/check` and `/report`. Image URLs may point elsewhere (see below) |
| User-Agent | `XCVario/<fw>` (e.g. `XCVario/2.2.2`) |
| Timeouts | Connect 10 s, response 15 s, download idle 20 s |
| Redirects | At most 3. Only to `https://`. GitHub release downloads redirect to a signed URL of about 1 kB, so the download client uses `buffer_size_tx = 2048` |
| Size limits | Request ≤ 2 kB, response ≤ 4 kB. A larger response is rejected as malformed |

Release images are hosted as GitHub release assets of the public repository `hjr/XCVarioPure`, e.g. `https://github.com/hjr/XCVarioPure/releases/download/2.2.0/xcvario_pur-2.2.0.bin`. xcvario.com only holds their metadata and the transition table. The image's integrity does not depend on the host, because of the signature in §6.

## 3. Check request — `POST /check`

```json
{
  "proto": 1,
  "device_id": "3f9a0c51d2e87b44",
  "serial": "4711",
  "key_ids": [1],
  "components": [
    {
      "product": "xcvario_pure",
      "hw_rev": 5,
      "fw": "2.2.0",
      "chip_rev": 3,
      "flash_mb": 4,
      "max_size": 1966080,
      "rollback": false,
      "install": true
    },
    {
      "product": "CanMagSens",
      "hw_rev": 1,
      "fw": "7",
      "build": "2025-03-14T10:22",
      "max_size": null,
      "install": false
    }
  ]
}
```

### 3.1 Device-level fields

| Field | Type | Source in firmware | Meaning |
|---|---|---|---|
| `proto` | int | constant | Protocol version, currently `1` |
| `device_id` | string(16 hex) | first 8 bytes of SHA-256(`"xcvario-update-v1"` + MAC), hex | Stable and unique per XCVario. The raw MAC is not disclosed. Used for staged rollout and statistics |
| `serial` | string | `SetupCommon::getDefaultID()` | The 4-digit S/N shown in the menu. Informational only: it is not unique |
| `key_ids` | int[] | constant `[1]` | The release signing key the XCVario accepts (§6). There is only key 1; the field stays for protocol stability |
| `components` | array | | The main component first, then peripherals. 1–8 entries |

### 3.2 Component fields

| Field | Type | Main (`xcvario_pure`) | MagSens (`CanMagSens`) | Meaning |
|---|---|---|---|---|
| `product` | string | `esp_app_get_description()->project_name` | fixed `CanMagSens` (same string as its image's `esp_app_desc`, see `Webserver.cpp`) | Component type. The host keys releases on it |
| `hw_rev` | int | `hardwareRevision` (`e_hardware_rev_t`): 2=XCV-20, 3=XCV-21, 4=XCV-22, 5=XCV-23, 7=XCV-25 | `1` until MagSens reports a hardware revision | Hardware variant of this component |
| `fw` | string | `FW_VERSION` (`git describe --tags --dirty`) | `release_number` from `$PMSV` | Running firmware of this component, grammar in §7 |
| `build` | string | — (optional) | `build_dateandtime` from `$PMSV` | Informational |
| `chip_rev`, `flash_mb` | int | `esp_chip_info`, flash size | omitted until known | Optional hardware details |
| `max_size` | int\|null | size of the inactive OTA partition | `null` = unknown | Largest image the component can take. With `null` the host applies the release's own limit |
| `rollback` | bool | `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` of the bootloader | omitted | Whether the component falls back automatically if a new image fails to boot |
| `install` | bool | `true` | `false` until the CAN transfer (§5.2) is implemented | Whether this XCVario firmware can install an image into this component now |

A peripheral is listed only when it answered with its version during this update session. When the XCVario can't install into a component yet (`install: false`), the host still evaluates offers for it. The device shows those offers as *"MagSens 8 available (install via web upload)"* and does not offer to download them. This tells pilots about peripheral updates even before the CAN path exists, and it gives the host statistics on installed peripheral versions.

The host must ignore unknown fields and unknown `product`s, and so must the device. New fields and new products can be added without bumping `proto`. Fields can be removed or reinterpreted only with a `proto` bump.

## 4. Check response

### 4.1 Body

HTTP 200 for every handled request, including "no update". Other HTTP codes mean "service unavailable" to the device.

```json
{
  "proto": 1,
  "status": "ok",
  "message": "",
  "offers": [
    {
      "id": 42,
      "product": "xcvario_pure",
      "kind": "fix",
      "version": "2.2.2",
      "title": "Fix release",
      "date": "2026-12-10",
      "notes_url": "https://xcvario.com/release/2-2-2",
      "url": "https://github.com/hjr/XCVarioPure/releases/download/2.2.2/xcvario_pur-2.2.2.bin",
      "size": 1534208,
      "sha256": "9b1c…(64 hex)",
      "key_id": 1,
      "sig": "MEUCIQ…(base64 DER ECDSA)"
    }
  ]
}
```

| Field | Meaning |
|---|---|
| `status` | `ok`: offers follow (possibly empty). `up_to_date`: nothing to do. `unknown_device`: unknown product or hw_rev. `blocked`: this device or version must not update (e.g. a known incompatibility). `proto_unsupported` |
| `message` | Optional text, ≤ 60 chars, shown to the pilot as is. Plain ASCII |
| `offers` | Flat list over all components, at most 3 per `product`, **recommended first** within a product. The main component is listed first |
| `offers[].product` | The component this offer is for. It must be one of the requested `components[].product` |
| `offers[].id` | Release id on the host, echoed in the report |
| `offers[].kind` | `fix`, `feature`, `mandatory` (pre-selected and highlighted, but the pilot can still cancel), `downgrade` (only offered when the host explicitly decides so) |
| `offers[].version` | Target version, a clean public release (§7). The device drops main-firmware offers with an odd minor version |
| `offers[].title` | ≤ 20 chars, for the display list |
| `offers[].date` | Build date of the image, `YYYY-MM-DD`, from its `esp_app_desc_t.date`. Shown for the selected offer. Optional, older servers do not send it |
| `offers[].notes_url` | Release notes for humans. The device does not fetch it |
| `offers[].url` | HTTPS URL of the raw application `.bin` of that component |
| `offers[].size` | Exact byte size of the `.bin` |
| `offers[].sha256` | SHA-256 of the whole `.bin`, lowercase hex |
| `offers[].key_id` | Always `1` |
| `offers[].sig` | Base64 of the DER-encoded ECDSA P-256 signature over the binary SHA-256 (§6) |

### 4.2 Examples

Up to date:
```json
{ "proto": 1, "status": "up_to_date", "message": "2.2.2 is current", "offers": [] }
```

A fix and a feature update for the XCVario, plus a MagSens update:
```json
{ "proto": 1, "status": "ok", "message": "",
  "offers": [
    { "id": 42, "product": "xcvario_pure", "kind": "fix",     "version": "2.2.2", "title": "Fix release",   "...": "..." },
    { "id": 45, "product": "xcvario_pure", "kind": "feature", "version": "2.4.0", "title": "New flap menu", "...": "..." },
    { "id": 51, "product": "CanMagSens",   "kind": "fix",     "version": "8",      "title": "MagSens fix",   "...": "..." } ] }
```

`status` describes the overall answer: `up_to_date` only when no component has an offer. `unknown_device` only when the main component is unknown. Unknown peripherals are just skipped.

Unknown hardware:
```json
{ "proto": 1, "status": "unknown_device", "message": "Contact support", "offers": [] }
```

### 4.3 Report — `POST /report` (optional)

Sent at the start of the next online check (before `/check`) if a report is pending in NVS. It is never retried more than once.

```json
{ "proto": 1, "device_id": "3f9a0c51d2e87b44", "offer_id": 42,
  "product": "xcvario_pure", "from": "2.2.0", "to": "2.2.2", "result": "ok" }
```

`result` is one of: `ok`, `dl_fail`, `verify_fail`, `boot_fail` (rollback happened), `cancelled`. The host answers `204`. The device ignores the answer.

## 5. Download and install (device)

### 5.1 Main component (`xcvario_pure`)

The download uses `esp_http_client` and the `esp_ota_*` calls directly rather than `esp_https_ota`. This lets the device hash the stream and decide when to switch partitions.

1. Reject if `size` > the inactive OTA partition. Open `url` with the cert bundle and follow up to 3 redirects. HTTP 200 is required, and the `Content-Length`, if sent, must equal `size`.
2. Check the first 4 kB chunk before writing anything:
   - The `esp_app_desc_t` magic must be valid, and `project_name` must equal the offer's `product`.
   - `version` must equal `offers[].version`. A build with `-DFW_VERSION=…` sets `PROJECT_VER` to it, and IDF's default is the same `git describe`.
3. `esp_ota_begin()`, then `esp_ota_write()` chunk by chunk while updating SHA-256 over the stream. Progress = received / `size`.
4. After the last chunk: received length == `size`, SHA-256 == `sha256`, and the signature verifies (§6). Then `esp_ota_end()` (IDF image validation) and `esp_ota_set_boot_partition()`. On any failure: `esp_ota_abort()`, keep the running firmware, report the failure.
5. Store a pending report in NVS and reboot.

### 5.2 Peripheral components (`CanMagSens`) — reserved

The transfer over CAN is **not specified in this version**. The protocol fixes only the rules any future implementation must follow:

- The XCVario downloads the image itself and verifies `size`, `sha256` and `sig` (§6) **before** the first byte goes to the peripheral. The peripheral never receives an unverified image.
- The image's `esp_app_desc.project_name` must equal the offer's `product`. Its version must equal the offer's `version`, where the peripheral image carries a version field (to be defined for MagSens).
- The verified image cannot be staged in RAM (no PSRAM). Two options for the future implementation:
  - Stage it in the XCVario's inactive OTA partition, which is free and large enough, then stream it from flash over CAN. This is the preferred option, because it decouples the internet download from the CAN transfer.
  - Stream it while downloading, and verify the hash and signature before the peripheral activates it. This needs a commit/abort step in the peripheral protocol.
- The existing web-upload path (`Webserver.cpp`: `$PMSU` / firmware packets / `$PMSC` confirmations) is the starting point for the CAN transfer.
- After the transfer the XCVario re-reads `$PMSV` and reports the result (§4.3).

Until then `install: false` is sent for MagSens, and its offers are informational only.

### 5.3 Downgrades

If `version` < running `fw`, the device only accepts the offer when `kind == "downgrade"` and the pilot confirms a second prompt. This applies to every component.

Dev builds (§7) are handled like the release they are based on, so `2.1.3-154-gabc1234` gets the offers for 2.1.3. Prototypes without a valid release part never get an offer.

## 6. Trust model and signing

- **Transport authenticity** comes from TLS against the certificate bundle. It protects privacy and stops casual tampering, but it trusts whoever controls the web site.
- **Image authenticity** comes from one offline ECDSA P-256 key pair (key 1). The private key never goes on GitHub or the web server. Its public key is compiled into the XCVario firmware (`keys/update_key1.pub.pem`) and into the WordPress plugin. The same key signs main and peripheral images, so the XCVario can verify everything it installs or forwards. CI builds the image, but only the maintainer signs it, offline.
- **Signed data**: the SHA-256 of the complete `.bin` file. Signature = `ECDSA-P256(SHA-256(bin))`, DER-encoded, then base64. This is the same thing that
  ```
  openssl dgst -sha256 -sign xcv_update_key1.pem -out sig.der xcvario_pur-2.2.2.bin
  base64 -w0 sig.der
  ```
  produces. The device verifies with `mbedtls_pk_verify(MBEDTLS_MD_SHA256, hash, sig)`.
- **Version binding**: the version string sits inside the signed image (`esp_app_desc_t`), and the device compares it with the offer (§5.2). The host therefore cannot relabel an old signed image as new.
- **One key only**: there is deliberately no key selection or rotation scheme. Losing the private key means devices need a firmware with a new public key installed by web upload or USB, so keep an offline backup.
- **Rollback**: `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is currently off in the deployed bootloader. The bootloader cannot be updated over the air, so rollback is available only on units flashed over USB after it was enabled. The firmware calls `esp_ota_mark_app_valid_cancel_rollback()` after a successful boot (sensors up, display running). This is harmless when rollback is off.
- **Not covered**: Secure Boot and flash encryption. A person with USB access can still flash anything. That is intended for an open project.

## 7. Version grammar and ordering

```
fw      = release [ "-" commits "-g" sha ] [ "-dirty" ]
release = num *2( "." num )                    ; e.g. 2.1.13  or  7 (MagSens)
```

- Versions are ordered **numerically per part**, and a missing part counts as 0. So 2.1.13 > 2.1.4, and 8 > 7. Plain string comparison is wrong for the existing tags.
- Versions are only compared within one `product`.
- `2.1.13-4-gabc1234` (untagged commits after 2.1.13) counts as a **dev build** based on 2.1.13.
- `-dirty` also marks a dev build.
- For the transition table a dev build counts as its release part (2.1.13), the same as the device's own compare.
- Offered `version`s are always clean releases (tags).
- Release builds must be built from a clean tag, so that `FW_VERSION` = the tag. The CI workflow stamps tag builds with the plain tag.
- **Odd minor versions (x.ODD.y) are internal and never public.** Only x.EVEN.y releases are offered. A device running an odd minor version still gets the public offers. The rule is enforced at four points:
  1. CI (`.github/workflows/cmake.yml`) publishes a GitHub release only for even minor tags. Odd minors stay workflow artifacts, which need a login to download.
  2. `tools/sign_release.sh` refuses odd minor and dev images.
  3. The WordPress plugin refuses to add such a release and never offers one (`XCV_Evaluator::public_release`).
  4. The firmware drops such offers (`OnlineUpdate::publicRelease`).
- There is only one release channel.

## 8. Transition table (host side)

The host answers `/check` only from the transition table. The device has no update policy logic of its own besides the downgrade guard in §5.

### 8.1 Releases

| Column | Example | Note |
|---|---|---|
| `id` | 42 | |
| `product` | `xcvario_pure` | Or `CanMagSens` |
| `version` | `2.2.2` | |
| `hw_revs` | `3,4,5,7` | Hardware the image runs on (the component's own `hw_rev`) |
| `url` | GitHub release asset | The plugin downloads it once on save, reads product and version, and computes `size` and `sha256` |
| `sig` | `MEUC…` | Pasted from the signing tool. The plugin checks it against key 1 on save |
| `title`, `notes_url` | | |
| `build_date` | `2026-12-10` | Read from the image on save. For older rows "Recheck" fills it in |
| `enabled` | true | A disabled release is never offered |

### 8.2 Transitions

| Column | Example | Note |
|---|---|---|
| `product` | `xcvario_pure` | The component this row applies to |
| `from` | `>=2.1.0 <2.2.2` | Version range on the release part of the component's `fw`. Exact versions are allowed |
| `requires_main` | `>=2.2.0` | Optional, only for peripheral rows: the XCVario main version needed, e.g. for a changed CAN protocol |
| `hw_revs` | `*` | Or a list |
| `to` | release id 42 | |
| `kind` | `fix` | `fix`, `feature`, `mandatory`, `downgrade` |
| `priority` | 10 | Orders the offers. The highest comes first |
| `rollout_pct` | 100 | Staged rollout: match only if `int(device_id[0:4],16) % 100 < rollout_pct` |
| `enabled` | true | |

### 8.3 Evaluation

1. Validate the request. Unknown main `product` or `hw_rev` → `unknown_device`. Skip unknown peripheral products.
2. For each component, collect enabled rows of that `product` where:
   - the release part of the component's `fw` (dev builds included) lies in `from`, its `hw_rev` is in `hw_revs`, the rollout bucket matches, and `requires_main` (if set) is met by the main component's `fw`;
   - the target release is enabled, is a public release (§7), supports `hw_rev`, and has `size ≤ max_size` (when `max_size` is not null);
   - the request lists key 1 in `key_ids`.
3. Drop targets equal to the component's running release.
4. Per component: sort by `priority`, then by version descending. Remove duplicate targets. Keep at most 3.
5. Concatenate, main component first. Empty → `up_to_date`.

Offers for components with `install: false` are evaluated the same way. Their size limit isn't checked, because there is no `max_size`.

Multi-step migrations (e.g. a release that must be passed through for an NVS migration) are written as rows that only lead to the intermediate release. The device takes one hop per check. When an XCVario update and a peripheral update depend on each other, `requires_main` makes sure the XCVario is updated first.

## 9. Privacy

The device sends only: product, hardware revision and firmware version of each component, the hashed `device_id`, the 4-digit menu serial, the chip and flash parameters, and the update result. It sends no raw MAC, no position, no flight data and no settings. The host keeps request logs only for statistics, e.g. version distribution. This section goes into the user manual.

## 10. Implementation

**Firmware**
- `main/driver/web_ota/OnlineUpdate.{h,cpp}`: the client. A worker task runs the WiFi station, `/check`, `/report`, download, SHA-256, ECDSA verification and install.
- `main/driver/web_ota/OnlineUpdateScreen.{h,cpp}`: the update-mode UI (connect, offer list, progress, result). It reboots at the end.
- `main/setup/SubMenuOTA.cpp`: AP scan and select, password entry (the stored password is never shown, only `****`; a new one is stored only after a successful test login via `WifiApSta::testStaLogin`, and deleted when a login fails with a wrong password; an open network is stored as a single space). AP and PW are locked while Bluetooth is in use, since WiFi and BT can't run together. *Update: Cancel / Check online (only with a stored password) / Start Webserver*. This menu is now in release builds too.
- `main/sensor.cpp`: boots into the online update for `software_update == SW_UPDATE_ONLINE`. Calls `esp_ota_mark_app_valid_cancel_rollback()` after a successful boot.
- `main/protocol/nmea/MagSensMsg.cpp`: stores the `$PMSV` release in `magsens_release` (`MAGS_REL`).
- `keys/update_key1.pub.pem`: embedded public key 1. The private key stays offline (default `~/.xcvario-keys/xcv_update_key1.pem`).
- `tools/sign_release.sh <image.bin>` or `--github <tag>`: refuses dev and odd minor images, prints product, version, size, sha256, URL and sig, and checks the signature against the public key.

**Host**: `tools/wordpress/xcvario-update/`
- Installed as a normal plugin, with tables `xcv_releases`, `xcv_transitions`, `xcv_devices` and `xcv_reports`.
- Admin menu *XCVario Updates*:
  - *Releases*: add a release from its image URL and signature. The plugin downloads the image once, reads product and version, and verifies the signature and the odd-minor rule before accepting it. *Recheck* downloads it again and warns if the hosted file changed.
  - *Transitions*: the table, plus a dry-run box.
  - *Statistics*.
- `includes/class-xcv-evaluator.php` holds the §8 logic without WordPress. Run its tests with `php tests/test-evaluator.php`.
- Database version 2 (plugin 1.1.0) drops the channel, key and dev columns of 1.0.0 on upgrade.

**Release workflow**
1. Tag an even minor version, e.g. `git tag 2.2.0 && git push --tags`, in `hjr/XCVarioPure`.
2. CI builds it with the plain tag as version and publishes the GitHub release with `xcvario_pur-2.2.0.bin`.
3. `tools/sign_release.sh --github 2.2.0` downloads and signs the published asset offline, and prints URL and signature.
4. WordPress *XCVario Updates → Releases → Add release*: paste the URL and signature.
5. *Transitions*: add a row to the new release, and check it with the dry run.

**Limits and follow-ups**
- The password editor allows 32 characters, and `ota_pwd` is a 40-byte `t_tenchar_id`. Longer WPA keys need a longer settings type and another entry method.
- `rollback` is reported from the app's own sdkconfig. It is only correct while the bootloader is built from the same configuration.
- MagSens installation over CAN (§5.2) is still open.

## 11. Open points

- Whether `serial` should be sent at all, given that it is not unique.
- The MagSens CAN transfer (§5.2): staging in the inactive OTA partition vs. streaming, and a commit/abort message in the MagSens protocol.
- Whether MagSens should report a hardware revision in `$PMSV`.
