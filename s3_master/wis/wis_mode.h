// =============================================================================
// wis/wis_mode.h - Standalone packed multi-model SAAB WIS 3.0 viewer (targetMode 2)
// -----------------------------------------------------------------------------
// Full-PSRAM standalone mode: display + FT5x06 touch + exclusive microSD only.
// ZERO CAN / UART activity. Data lives in /wis/ on the microSD card:
//   /wis/models.tsv                 code \t display_name \t years_csv \t default_year
//   /wis/bookmarks.txt              model_code \t year \t doc_id \t title
//   /wis/<code>/ch_<year>.tsv       ch_id \t ch_name \t doc_count
//   /wis/<code>/toc_<year>.tsv      ch_id \t subsystem \t doctype \t fig_cnt \t doc_id \t title
//   /wis/<code>/dtc.tsv             dtc_code \t doc_id \t year \t title
//   /wis/<code>/docs.idx|imgs.idx   "WIDX" + u32 count + count x {char key[24]; u32 off; u32 len}
//   /wis/<code>/docs.dat|imgs.dat   concatenated UTF-8 docs / baseline JPEGs
// Entry is wisStandaloneRun() (declared in games/game_boot.h, never returns).
// =============================================================================
#ifndef S3_MASTER_WIS_WIS_MODE_H
#define S3_MASTER_WIS_WIS_MODE_H

#include <Arduino.h>

void wisStandaloneRun();

// Lightweight DTC -> WIS document lookup used by the ICM67 QuickDtc screen (normal mode).
// Scans /wis/<model>/dtc.tsv for dtcCode (case-insensitive exact match on the code column).
// Caller must hold Spi2Guard(true). Returns true and fills docIdOut on a match.
bool wisLookupDtcDoc(const char* model, const char* dtcCode, char* docIdOut, size_t docIdCap);

#endif // S3_MASTER_WIS_WIS_MODE_H
