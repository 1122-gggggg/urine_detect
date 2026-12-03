#include "interpret.h"
#include "roi_config.h"

// Clinical interpretation tables. One row per pad, indexed by level_idx that
// match_pad() returns (which is the index into color_ref.h's *_LV[] arrays).
//
// Severity rationale (per Taiwan 一般檢驗 reference ranges):
//   NORMAL    — typical healthy result; no follow-up needed.
//   CAUTION   — borderline / weak positive / atypical. Re-test or watch trend.
//   ABNORMAL  — clinically meaningful positive. Recommend professional review.
//
// Text is intentionally short (single line, ~30 全形 max) because the WiFi UI
// renders pads in a 2-column phone-screen layout. Long-form education belongs
// in a separate /help page, not here.
//
// `cause` is a one-line 病因/差別診斷 hint (~30 全形 max). It lists likely
// causes for that level. Level structure matches ASK Uritest 10A (衛署醫器
// 製字 001801) reference chart. Not a diagnosis — see clinical_disclaimer_zh().
//
// IMPORTANT: this is patient-facing screening, not diagnosis. The disclaimer
// at clinical_disclaimer_zh() must be shown alongside every result.

struct LevelText {
    Severity    sev;
    const char *zh;
    const char *cause;
};

// --- LEU (白血球) ---
// Neg / ± / + / ++ / +++
static const LevelText LEU_TXT[] = {
    { SEV_NORMAL,   "白血球陰性，未見泌尿道發炎跡象",         "無發炎跡象" },
    { SEV_CAUTION,  "白血球微量，建議多喝水後複驗",           "陰道分泌物污染、早期感染、樣本放置過久" },
    { SEV_ABNORMAL, "白血球陽性，可能有泌尿道感染",           "膀胱炎、尿道炎、陰道炎污染" },
    { SEV_ABNORMAL, "白血球中度陽性，建議就醫進一步檢查",     "急性膀胱炎、腎盂腎炎、前列腺炎" },
    { SEV_ABNORMAL, "白血球強陽性，疑似明顯泌尿道感染",       "嚴重泌尿道感染、腎盂腎炎、可能合併膿尿" },
};

// --- NIT (亞硝酸鹽) ---
// Neg / Pos1 / Pos2
static const LevelText NIT_TXT[] = {
    { SEV_NORMAL,   "亞硝酸鹽陰性，未檢出常見細菌代謝產物",   "無革蘭氏陰性菌感染跡象" },
    { SEV_ABNORMAL, "亞硝酸鹽弱陽性，疑似細菌性泌尿道感染",   "革蘭氏陰性菌感染（亞硝酸鹽濃度較低）" },
    { SEV_ABNORMAL, "亞硝酸鹽陽性，疑似細菌性泌尿道感染",     "大腸桿菌、克雷伯氏菌等革蘭氏陰性菌感染" },
};

// --- URO (尿膽素原) ---
// 0.1 / 1 / 2 / 4 / 8 mg/dL — 0.1~1 normal
static const LevelText URO_TXT[] = {
    { SEV_NORMAL,   "尿膽素原正常範圍",                       "正常肝膽代謝" },
    { SEV_NORMAL,   "尿膽素原偏高但仍屬正常",                 "輕度脫水、生理變異" },
    { SEV_CAUTION,  "尿膽素原略升高，建議追蹤",                "輕度溶血、肝功能初期異常" },
    { SEV_ABNORMAL, "尿膽素原異常，可能與肝膽功能相關",        "急慢性肝炎、肝硬化、溶血性貧血" },
    { SEV_ABNORMAL, "尿膽素原顯著升高，建議就醫",              "嚴重肝病、嚴重溶血、需排除膽道阻塞" },
};

// --- PRO (蛋白質) ---
// Neg / ± / +30 / ++100 / +++300 / ++++1000 mg/dL
static const LevelText PRO_TXT[] = {
    { SEV_NORMAL,   "尿蛋白陰性",                              "腎絲球功能正常" },
    { SEV_CAUTION,  "尿蛋白微量，可能為生理性，建議複驗",        "發燒、運動、姿勢性蛋白尿" },
    { SEV_CAUTION,  "尿蛋白輕度陽性 (30 mg/dL)",               "早期腎絲球病變、發燒、激烈運動" },
    { SEV_ABNORMAL, "尿蛋白中度陽性 (100 mg/dL)，建議追蹤腎功能", "腎絲球腎炎、糖尿病腎病、高血壓腎病" },
    { SEV_ABNORMAL, "尿蛋白明顯陽性 (300 mg/dL)，建議就醫",     "中度腎臟疾病、糖尿病腎病、子癇前症" },
    { SEV_ABNORMAL, "尿蛋白大量陽性 (>=1000 mg/dL)，請儘速就醫", "腎病症候群、嚴重腎絲球疾病" },
};

// --- pH ---
// 5.0 / 6.0 / 6.5 / 7.0 / 7.5 / 8.0 / 8.5
static const LevelText PH_TXT[] = {
    { SEV_CAUTION,  "酸性偏高 (pH 5.0)，注意飲水與飲食",        "高蛋白飲食、脫水、代謝性酸中毒、酮酸中毒" },
    { SEV_NORMAL,   "pH 6.0，屬正常偏酸範圍",                   "正常飲食代謝" },
    { SEV_NORMAL,   "pH 6.5，正常",                             "正常範圍" },
    { SEV_NORMAL,   "pH 7.0，正常",                             "正常範圍" },
    { SEV_NORMAL,   "pH 7.5，正常偏鹼",                         "素食、餐後鹼潮現象" },
    { SEV_CAUTION,  "pH 8.0，鹼性偏高，留意飲食與感染風險",      "素食、嘔吐、尿素分解菌 (變形桿菌) 感染" },
    { SEV_ABNORMAL, "pH 8.5，明顯鹼性，建議就醫評估",            "持續性鹼性尿、尿素分解菌感染、腎小管酸化異常" },
};

// --- BLD (潛血) ---
// Neg / ±non-hem / ±hem / + / ++ / +++
static const LevelText BLD_TXT[] = {
    { SEV_NORMAL,   "潛血陰性",                                "無血尿跡象" },
    { SEV_CAUTION,  "微量非溶血反應，建議複驗",                 "肌紅蛋白尿、激烈運動、橫紋肌溶解早期" },
    { SEV_CAUTION,  "微量溶血反應，建議複驗",                   "月經污染、輕微泌尿道刺激、輕度感染" },
    { SEV_ABNORMAL, "潛血陽性，建議就醫排除結石或感染",         "腎或膀胱結石、泌尿道感染、外傷、腫瘤早期" },
    { SEV_ABNORMAL, "潛血中度陽性，請就醫",                     "腎結石、急性膀胱炎、腎絲球腎炎" },
    { SEV_ABNORMAL, "潛血強陽性，請儘速就醫",                   "嚴重血尿，疑似結石、腫瘤或腎臟疾病" },
};

// --- SG (比重) ---
// 1.000 / 1.005 / 1.010 / 1.015 / 1.020 / 1.025 / 1.030 — 1.005~1.030 normal
static const LevelText SG_TXT[] = {
    { SEV_CAUTION,  "比重 1.000，過度稀釋，疑似攝水過量",        "尿崩症、過度飲水、利尿劑、慢性腎衰竭" },
    { SEV_NORMAL,   "比重 1.005，偏稀",                         "飲水偏多" },
    { SEV_NORMAL,   "比重 1.010，正常",                         "正常" },
    { SEV_NORMAL,   "比重 1.015，正常",                         "正常" },
    { SEV_NORMAL,   "比重 1.020，正常",                         "正常" },
    { SEV_NORMAL,   "比重 1.025，正常偏濃",                     "飲水偏少" },
    { SEV_CAUTION,  "比重 1.030，偏濃，建議多補充水分",          "脫水、糖尿、高蛋白尿、顯影劑殘留" },
};

// --- KET (酮體) ---
// Neg / ±5 / +15 / ++40 / +++80 / ++++160 mg/dL
static const LevelText KET_TXT[] = {
    { SEV_NORMAL,   "酮體陰性",                                "正常代謝" },
    { SEV_CAUTION,  "酮體微量 (5 mg/dL)，可能因空腹或運動",     "空腹、長時間運動、低碳水化合物飲食" },
    { SEV_CAUTION,  "酮體輕度陽性 (15 mg/dL)",                 "飢餓、嚴格節食、孕吐、嘔吐脫水" },
    { SEV_ABNORMAL, "酮體中度陽性 (40 mg/dL)，注意飲食與血糖",  "飲食或血糖控制不佳、持續嘔吐脫水" },
    { SEV_ABNORMAL, "酮體高度陽性 (80 mg/dL)，建議就醫",        "糖尿病酮酸中毒疑慮、嚴重脫水" },
    { SEV_ABNORMAL, "酮體極高 (>=160 mg/dL)，請儘速就醫",       "嚴重糖尿病酮酸中毒、需急診評估" },
};

// --- BIL (膽紅素) ---
// Neg / + / ++ / +++
static const LevelText BIL_TXT[] = {
    { SEV_NORMAL,   "膽紅素陰性",                              "肝膽功能正常" },
    { SEV_ABNORMAL, "膽紅素陽性，建議追蹤肝膽功能",             "肝炎初期、膽道輕度阻塞、藥物性肝損" },
    { SEV_ABNORMAL, "膽紅素中度陽性，建議就醫",                 "病毒性肝炎、藥物性肝損傷、膽道阻塞" },
    { SEV_ABNORMAL, "膽紅素強陽性，請儘速就醫",                 "肝硬化、嚴重膽道阻塞、急性肝衰竭" },
};

// --- GLU (葡萄糖) ---
// Neg / ±0.1 / +0.25 / ++0.5 / +++1 / ++++2 g/dL
static const LevelText GLU_TXT[] = {
    { SEV_NORMAL,   "尿糖陰性",                                "腎臟糖閾正常" },
    { SEV_CAUTION,  "尿糖微量 (0.1 g/dL)，建議複驗",            "餐後短暫高血糖、孕婦生理性、腎性糖尿" },
    { SEV_CAUTION,  "尿糖輕度陽性 (0.25 g/dL)，注意血糖",       "糖尿病初期、暫時性高血糖、類固醇影響" },
    { SEV_ABNORMAL, "尿糖中度陽性 (0.5 g/dL)，建議就醫評估血糖", "控制不佳的糖尿病、新發糖尿病" },
    { SEV_ABNORMAL, "尿糖明顯陽性 (1 g/dL)，建議就醫",          "中度糖尿病、腎性糖尿、胰臟疾病" },
    { SEV_ABNORMAL, "尿糖大量陽性 (>=2 g/dL)，請儘速就醫",      "嚴重高血糖、糖尿病酮酸中毒風險" },
};

// Pad table — order MUST match PAD_NAMES in roi_config.h.
struct PadInterpret {
    const LevelText *rows;
    int              n_rows;
};
static const PadInterpret PAD_INTERPRET[N_PADS] = {
    { LEU_TXT, sizeof(LEU_TXT) / sizeof(LEU_TXT[0]) },
    { NIT_TXT, sizeof(NIT_TXT) / sizeof(NIT_TXT[0]) },
    { URO_TXT, sizeof(URO_TXT) / sizeof(URO_TXT[0]) },
    { PRO_TXT, sizeof(PRO_TXT) / sizeof(PRO_TXT[0]) },
    { PH_TXT,  sizeof(PH_TXT)  / sizeof(PH_TXT[0])  },
    { BLD_TXT, sizeof(BLD_TXT) / sizeof(BLD_TXT[0]) },
    { SG_TXT,  sizeof(SG_TXT)  / sizeof(SG_TXT[0])  },
    { KET_TXT, sizeof(KET_TXT) / sizeof(KET_TXT[0]) },
    { BIL_TXT, sizeof(BIL_TXT) / sizeof(BIL_TXT[0]) },
    { GLU_TXT, sizeof(GLU_TXT) / sizeof(GLU_TXT[0]) },
};

void interpret_pad(PadReading &rd, int pad_idx) {
    if (pad_idx < 0 || pad_idx >= N_PADS) {
        rd.severity      = SEV_UNKNOWN;
        rd.clinical_text = "無法判讀";
        rd.cause_text    = "-";
        return;
    }
    if (!rd.valid) {
        rd.severity      = SEV_UNKNOWN;
        rd.clinical_text = "感測區無有效像素，請重新對位";
        rd.cause_text    = "ROI 未對準，無有效像素";
        return;
    }
    const PadInterpret &pi = PAD_INTERPRET[pad_idx];
    const int li = rd.match.level_idx;
    if (li < 0 || li >= pi.n_rows) {
        rd.severity      = SEV_UNKNOWN;
        rd.clinical_text = "無法對應到參考色階";
        rd.cause_text    = "色階比對失敗，可能光線或樣本污染";
        return;
    }
    const LevelText &lt = pi.rows[li];
    rd.clinical_text = lt.zh;
    rd.cause_text    = lt.cause;

    // Downgrade severity (toward CAUTION) when the reading is shaky — same
    // matched level is less trustworthy if σL was high or the runner-up was
    // close. We never escalate, only soften, to avoid scaring patients with
    // SEV_ABNORMAL on noisy data.
    if ((!rd.stable || !rd.confident) && lt.sev == SEV_ABNORMAL) {
        rd.severity = SEV_CAUTION;
    } else {
        rd.severity = lt.sev;
    }
}

const char *clinical_disclaimer_zh() {
    return "本結果僅供居家初步參考，非醫療診斷。"
           "如有疑似異常，請洽合格醫療院所進一步檢驗。";
}
