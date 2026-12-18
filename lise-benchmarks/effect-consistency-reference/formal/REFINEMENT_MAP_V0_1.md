# LISE refinement map v0.1 â formal model, Rust owner, durability, and histories

**Status:** reviewable mapping proposal; **not a refinement proof**.  
**Date:** 18 December 2026.

## Purpose

LISE now has several independently useful artifacts, each with a different abstraction boundary. This document identifies the state and event correspondences needed to compare them without collapsing their claims.

The intended chain is:

`TLA+ transition model` â `frozen provider histories / oracle` â `ResourceOwnerV1` â `same-host durable journal + fake provider` â `future cross-host provider adapter`.

The concurrent real-time reservation checker in #6971 is a separate qualification axis. A sequential event trace or a passing finite-state model does not substitute for its invocation/response history and legal linearization search.

## Artifact ownership and claim ceiling

| Artifact | Owner / PR | What it models or implements | Does not establish |
|---|---|---|---|
| Rust `ResourceOwnerV1` | #6189 / #6970 | In-process one-owner admission, exact request scope, owner epoch, expiry, amount ceiling, nonce consumption, operation receipt | Durable restart safety, distributed linearizability, provider generation, real external effect |
| Durable test sandbox | #6189 / #6972 | Append-only owner WAL with sync, same-host POSIX writer lock, process-kill recovery, separate fake-provider idempotency journal | Cross-host partition safety, consensus, power-loss guarantee, real provider |
| Concurrent history corpus/checker | #6193 / #6971 | 48 frozen synthetic traces; legal sequentialization of concurrent reservation calls with real-time invocation/response precedence | Production implementation proof, real provider behavior, consensus protocol implementation |
| Provider fencing reference | #6193 / #7023 | Requested/provider/acknowledged generations, H49-H59, provider idempotency and rollback negative controls | Durable provider implementation, consensus, authenticated provider, physical observation |
| TLA+transition model | #6193 / #7041 | Bounded one-resource / one-authority protocol relation; applied-but-unacknowledged effect, UNKNOWN barrier, reconciliation and fault transitions | Refinement proof, multi-replica consensus, real networks, real provider, production credentials |

The claims in each row must remain separate. In particular, #6972's local WAL does not become distributed uniqueness, and #6971's abstract checker does not prove the production implementation is linearizable.

## State-variable mapping

| TLA+ v0.2 | #7023 Python reference | #6970 Rust / #6972 sandbox | Required correspondence |
|---|---|---|---|
| `acknowledgedGen` | `acknowledged_generations[(owner, resource)]` | `ResourceOwnerV1.authority_epoch` is the local authority epoch; **not currently the same state** | A production owner must carry the acknowledged provider generation separately from its local authority epoch. Do not alias them. |
| `providerGen` | `generations[(owner, resource)]` | No equivalent in #6970; fake provider journal in #6972 has no generation register | Add provider-side generation observation and check at the actual effect boundary before claiming refinement. |
| `providerHighWater` | Only implicit through rollback scenarios / generation state; explicit rollback violation appended | No high-water field in #6970/#6972 | Must be durable in the provider/resource failure domain; local owner WALÿñ¹¹½ÐÍÕÍÑ¥ÑÕÑ¸ð)ðÁ¹¥¹¹ðÉÅÕÍÑ}¹ÉÑ¥½¹Íl¡½Ý¹È°ÉÍ½ÕÉ¥uÁ±ÕÌ¥É¹É½´­¹½Ý±}¹ÉÑ¥½¹Íð9¼Ñ¥ÙÑ¥½¸µÉÅÕÍÐÉ½É¥¸ØäÜÀ¼ØäÜÈðAÉÍ¥ÍÐÉÅÕÍÐ%½¹ÉÑ¥½¸¹ÁÉ½¡¥¥ÐÍÕÁÉÍÍÍ¥½¸Õ¹Ñ¥°áÐÉ½¹¥±Ñ¥½¸¸ð)ðÁ¥±¥Ñ¥ÍðÁ¥±¥Ñ¥ÍmÁ¥±¥Ñå}¥uðÑÁ¥±¥ÑåXÅ½ÁÅÕ°¹½¸µ±½¹±°ÑÍÐµ½¹±äÉ¹Ð½¹ÍÑÉÕÑ¥½¸ð5ÀáÐÁÉ¥¹¥Á°½Ñ½È½Ý½É­þÆöBö7Föâ÷&W6÷W&6R÷W'÷6Rö÷FvW7B÷&V6VçB÷VæBöWö6öæöæ6RöW'fVÆG3²7'Föw&2fW&f6Föâ27FÆÂWFW&æÂâÀ§ÂäfÆvD6&ÆGÂæòF&V7FÇWVfÆVçB&÷fFW"÷W&Föâ7FFS²Föâ2Æöv6Â÷W&FöâBöfævW'&çBÂ3cs"÷væW"¦÷W&æÂ7F÷&W2&W6W'fFöâ&WVW7B·&V6VC²f¶R&÷fFW"ÆVFvW"7F÷&W2÷¶WöfævW'&çBÂæVVG2âWÆ6BGW&&ÆRF7F6ö÷WF&÷7FFRæB&÷fFW"÷W&Föâ6÷'&VÆFöââÀ§ÂFV×÷FVæ7ÂFV×÷FVæ7ÿÿÛÝÛ\\ÛÝ\ÙKÜ\][ÛÚY
WHH[Ù\[ÍMÌZÙK\ÝY\Ý\[Ù^\ÈÝÛ\
ÈÜ\][ÛQ[[Ù\[È[\]Y\ÝÛÛ\\HÙ^HØÛÜH[[Ù\[Ø[ÛXØ[^][Û^XÝNÈZÙK\ÝY\Z][Ü\ÈÝHX[\ÝY\ÝX\[YKYXÝÛÝ[YXÝØ\Ý[ÝÜX]Ú[ÈÜ\][ÛZÙK\ÝY\Ú[][]YYXÝÛÝ[[ÙXÝ[ÛYXÝÛÝ[]\ÝÛÛYHÛHÝY\]Y[ÙKÝÝÛ\\ÚYH\ÜÝ[\[ÛËÝY\Ý]ÛÛYX]ÛY\[ÙH\Ù\È]\[Y\ÈÝXÚ\ÈTQQÈÿÿÌREAýe}AýÄTBüÈSÓÕÓ[ZÙH\ÜÜÚ][ÛÈÍMÌZÙHÝY\Ý\[[Ú[\ØÙ\ÜÈÜ\ÚÝ[\Y\È]\Ý\Ý[ÝZ\ÚÝY\Ý]HÛHÝÛ\ÛÝÛYÙKÝÛ\Ý]ÛÛYXÈ[\]Z][[[Ý\[ÍÌÈÝ]HÍMÌ\È\XH\Ù\][Û[]HZ][Ü]È[ÜX[ÝÛ\SÓÕÓÝ]HXXÚ[H[ÙXÙH^XÚ]ÝÛ\Ý]\ÈÝXÚ\È\\YÈ\Ù\YÈÝXZ]YÈ[]\Z[]HÈÝY\\ÜYÈXÛÛÚ[YÈ]\\]X]HZ\ÜÚ[ÈXÚÈÚ]ÈYXÝÈÈ[Ú][ÛÙ][X\[ÂJÈXÝ[ÛÛÜÙ\Ý^\Ý[È][ÈZ][Ü]X[YXØ][ÛØ\KK_KK_KK_\]Y\ÝXÝ]][ÛÊVÍÌÈ\]Y\ÝÙÙ[\][ÛØXÝ]][ÛJÚ\ÈHÝ]H[Ú][ÛÈÎKRNH[ÛÈ]X[YHTH\ÜÜÚ][ÛÈZÙHSPQWÔTUQTÕQÈPÕUUSÓÐPÒ×ÔSSË\TÝY\XÝ]][ÛÍÌÈ\ÛÝ\ÙWØXÝ]]WÙÙ[\][ÛÈX[ÝY\Y\\ÈÝY\\X[]H[XZ[È[\ÜÝ[\[Û[]\XÝ]][ÛXÚØÍÌÈXÚÛÝÛYÙ[Y[]ÜÝ\ÜÛÙH]\ÝÝHX]Yÿÿÿun-applied. |
| `ReconcileProviderGeneration` | #7023 `reconcile_generation_activation` | Read-only query path needs independent authorization and availability qualification. |
| `IssueCapability` | #7023 `issue_capability`; #6970 test-only capability construction | #6970 prod minting authority; formal capability set is abstract. |

## Linearizability boundary: reuse #6971

#6971 is the owner of concurrent reservation histories and the independent real-time checker. It uses per-call invocation and completion times to search a legal sequentialiyation. Its frozen H005/H006/H007 controls distinguish one-winner, two-successful-reservation and changed-digest histories.

The correct workflow for a new concurrent race is:

1. Build an invocation/response history with operation ID, fingerprint, replica/epoch and provider disposition.
2. State the abstract one-shot reservation object and real-time precedence constraints.
3. Add an independently authored expected violation/result.
4. Run #6971's checker against that history.
5. Keep the sequential protocol/event model in #7041/#7023 as a separate cross-check.

Do not infer linearizability from H80's serialized reserve sequence, or from TLC on the one-authority model. A future cross-host implementation test needs real independent hosts, network partition/restart control, invocation/response capture and the #6971 checker.

## Refinement obligations before any refinement claim

A neal refinement argument will require, at minimum:

1. **State mapping:** each concrete Rust/journal/provider state maps to exactly one abstract TLA+ state or an explicitly allowed stuttering stateÿÿÿÈ¸¨©Ñ½µ¥¥Ñäè¨¨½Ý¹ÈÉÍÉÙÑ¥½¸ÕÉ¥±¥Ñä°¹½¹½¹ÍÕµÁÑ¥½¸¹½ÕÑ½àÉÑ¥½¸¡Ù½¹½Õµ¹Ñ±¥¹É¥éÑ¥½¸Á½¥¹Ð¸(Ì¸¨©AÉ½Ù¥È½ÕÁ±¥¹è¨¨ÁÉ½Ù¥ÈÑ¥Ù¹ÉÑ¥½¸¹¥µÁ½Ñ¹äÉ¡­äÑ¡ÍµÑÕ°ÐµÉÑ¥¹ÉÍ½ÕÉ½¸ÙÉäÉ½ÕÑ¸(Ð¸¨©ÉÍ É½ÙÉäè¨¨ ÕÉ±ÝÉ¥Ñ½¥ÍÁÑ ½¬½Õ¹Éä¡ÌÉÍÑÉÐµÁÁ¥¹¹É½ÙÉäÑÉ¹Í¥Ñ¥½¸¸(Ô¸¨©U¹­¹½Ý¸½ÕÑ½µÌè¨¨ÑÈÁÉ½Ù¥Èµä¡ÙÁÁ±¥¸ÐÕÐÑ¡½Ý¹È¡Ì¹½ÐÉ¥Ù¸­¹½Ý±µ¹Ð°½Ý¹È½ÕÑ½µÉµ¥¹ÌU9-9=]8¹±½­Ì½¹±¥Ñ¥¹½¹ÜµÕÑÑ¥½¹Ì¸(Ø¸¨©Iµ½¹±äÉ½ÙÉäè¨¨É½¹¥±¥Ñ¥½¸¥ÌÍÁÉÑ±äÕÑ¡½É¥é¹Éµ¥¹ÌÙ¥±±ÕÉ¥¹µÕÑÑ¥½¸ÁÕÍ¸(Ü¸¨©½¹ÕÉÉ¹äè¨¨µÕ±Ñ¤µÉÁ±¥¡¥ÍÑ½É¥ÌÁÍÌØäÜÄÝ¥Ñ É°µÑ¥µÁÉ¹ìÍ¥¹±ÍÉ¥±¥éµÕÑ¡½É¥ÑäQ1¬µ½°¥Ì¹½Ð¹½Õ ¸(à¸¨©9Ñ¥Ù½¹ÑÉ½±Ìè¨¨ÁÉ½Ù¥È¹ÉÑ¥½¸É½±±¬°¥µÁ½Ñ¹äÉ½±±¬¹¥ÉÐµÉ½ÕÑåÁÍÌÁÉ½ÕÑ¡áÁÑµ¥¹¥µ¥é½Õ¹ÑÉáµÁ±Ì¸(ä¸¨©Ù¥¹¥ÍÑ¥¹Ñ¥½¸è¨¨ÁÉ½Ù¥ÈÉÁ½ÉÐ°¥¹Á¹¹Ð½ÍÉÙÑ¥½¸¹¥¹±¥ÑäÉÍÁÉÑÍÑÑÌì¹¼ÍÕÍÌ±¥´É½´ÁÉ½Ù¥È­¹½Ý±µ¹Ð±½¹¸((-¹½Ý¸ÍÑÉÑ¥½¸µ¥ÍµÑ¡ÌÑ¼ÉÍ½±Ù((´Q1­¡ÌÿööæR6W&Æ¦VBWF÷&G²3csWÆ6FÇ&W&W6VçG26öæ7W'&VçB&W6W'fFöç2æB×VÇFÆR&WÆ62â6W&FR×VÇF×&WÆ6f÷&ÖÂÖöFVÂ2æVVFVB&Vf÷&Rf÷&ÖÆ¦ær6öç6Vç7W2à¢Ò3csÆö6ÂWF÷&GöWö62æ÷B&÷fFW"&÷fFW$vVæ²G&VB26W&FR7FFRà¢Ò3cs"w2&÷fFW"FV×÷FVæ7¦÷W&æÂ2¶WVB'÷væW"²÷W&FöâBæB7F÷&W2&WVW7BfævW'&çBâ&÷fFW"×ÆVÖVçFFöç2ÖfRFffW&VçB¶W66÷RÂ&WFVçFöâÂ&VvöæÂæB6ævVB×ÆöB'VÆW3²6VR·&÷fFW"VÆf6FöâÖG&ÒââöF7G&'WFVBõ$õdDU%ôTddT5EõTÄd4DôåôÔE$õcóæÖBà¢Ò3cs"w27&6&æW722FW7BÖöæÇæBW6W2f¶R&÷fFW#²æò&öGV7Föâ7&VFVçFÇ2ÂVæGöçBÂ&÷fFW"v×vFW"&Vv7FW"÷"æFWVæFVçBWFW&æÂö'6W'fFöâW7G2à¢ÒFRDÄ¶ÖöFVÂw2W7B&WVW7B÷&W7öç6RF7÷6Föç2&Ræ÷BÆÂ&W&W6VçFVB26W&FR7Föç3²sÔS&VÖç2FRWV7WF&ÆRöÆWfVÂ&VfW&Væ6Rf÷"FW6RF7÷6Föç2à¢ÒFRDÄ²ÖöFVÂFöW2æ÷B7W'&VçFÇæ6ÇVFR&VÂWF¦VâõtÕ4R7'Föw&2fW&f6FöâÂ'VFvWBÆVFvW"Â÷"&÷fFW"×7V6f2&WFVçFöâvæF÷râcÔsÂ2ÔæBÕ2VÆg6VÆV7FVB'7G&7B6VÖçF72öæÇà ¢2266WFæ6RöbF2Ö  ¥F2Fö7VÖVçB2&WfWrBâBÖ&RW6VBFòFW6vâ7&÷72Ö6V6²FW7G2Â'WBB2æ÷BG6VÆbfW&f6Föâ'Ff7BâvVâ6öæ7&WFR×ÆVÖVçFFöâ6÷'&W7öæFVæ6R2FFVBÂ&V6÷&C ¢ÒW7B6÷W&6R6öÖÖB4À¢ÒÖöFVÂ÷FööÂfW'6öâæBFvW7BÀ¢ÒG&6Rö6÷'W2fW'6öâæBfGW&RFvW7BÀ¢Ò6öæ7&WFR×FòÖ'7G&7B7FFRÖÀ¢ÒV66V6¶VBG&ç6Föâ6Æ72À¢ÒÆÂ77V×Föç2æBöÖGFVBG&ç6Föç2À¢ÒÖæÖ¦VB6÷VçFW&W×ÆW2æBW7BÖVB4'Vç2à ¥VçFÂF÷6RW7BÂFW67&&RFRv÷&²2¢§6W&FR×WGVÆÇ6ÆÆVævær&VfW&Væ6RÖöFVÇ2¢¢Âæ÷B&VfæVB÷"f÷&ÖÆÇfW&fVB×ÆVÖVçFFöâà ÿÿÿ