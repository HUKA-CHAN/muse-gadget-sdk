/* Boot PIN lock screens: see muse_pin_ui.h. Layout is sized from the
 * panel so the same code fits 320x240 (MuseChan) and the 466x466 round
 * panel (Moka-chan), where the keypad stays inside the inscribed square
 * so no key falls in a cut-off corner. */
#include "muse_pin_ui.h"
#include "muse_pin.h"

#include <stdio.h>
#include <string.h>

#include "lvgl.h"

typedef enum {
    FLOW_NONE,
    FLOW_UNLOCK,      /* boot: enter the PIN */
    FLOW_SETUP_1,     /* first boot / turn on: new PIN */
    FLOW_SETUP_2,     /* ... again */
    FLOW_MENU,        /* settings: Change / Turn off / Cancel */
    FLOW_CUR_CHANGE,  /* settings change: current PIN first */
    FLOW_CUR_OFF,     /* settings turn off: current PIN first */
    FLOW_NEW_1,
    FLOW_NEW_2,
} flow_t;

static lv_obj_t *s_card, *s_title, *s_dots, *s_msg, *s_keys, *s_menu;
static flow_t s_flow = FLOW_NONE;
static char s_entry[MUSE_PIN_DIGITS + 1];
static int s_len;
static char s_first[MUSE_PIN_DIGITS + 1]; /* setup/change: the first entry */
static int s_w, s_h;
static int s_peek = -1;      /* index briefly shown as its digit, or -1 */
static lv_timer_t *s_peek_timer;

static const char *const KEY_MAP[] = {
    "1", "2", "3", "\n",
    "4", "5", "6", "\n",
    "7", "8", "9", "\n",
    "C", "0", "<", "",
};

static void set_msg(const char *text)
{
    if (s_msg) lv_label_set_text(s_msg, text);
}

static void draw_dots(void)
{
    char buf[MUSE_PIN_DIGITS * 2];
    int n = 0;
    for (int i = 0; i < MUSE_PIN_DIGITS; i++) {
        buf[n++] = i == s_peek ? s_entry[i] : (i < s_len ? '*' : '-');
        if (i + 1 < MUSE_PIN_DIGITS) buf[n++] = ' ';
    }
    buf[n] = 0;
    lv_label_set_text(s_dots, buf);
}

static void peek_off(lv_timer_t *t)
{
    (void)t;
    s_peek = -1;
    s_peek_timer = NULL;
    if (s_dots) draw_dots();
}

static void peek_digit(void)
{
    /* Show the digit just typed for ~0.5 s, then back to '*', like a
     * phone PIN pad, so a mistyped digit is visible at once. */
    s_peek = s_len - 1;
    if (s_peek_timer) lv_timer_delete(s_peek_timer);
    s_peek_timer = lv_timer_create(peek_off, 500, NULL);
    lv_timer_set_repeat_count(s_peek_timer, 1);
}

static void peek_clear(void)
{
    s_peek = -1;
    if (s_peek_timer) {
        lv_timer_delete(s_peek_timer);
        s_peek_timer = NULL;
    }
}

static void show_flow(flow_t flow, const char *title)
{
    peek_clear();
    s_flow = flow;
    s_len = 0;
    s_entry[0] = 0;
    lv_label_set_text(s_title, title);
    set_msg("");
    draw_dots();
    bool menu = flow == FLOW_MENU;
    lv_obj_set_flag(s_keys, LV_OBJ_FLAG_HIDDEN, menu);
    lv_obj_set_flag(s_dots, LV_OBJ_FLAG_HIDDEN, menu);
    lv_obj_set_flag(s_menu, LV_OBJ_FLAG_HIDDEN, !menu);
    lv_obj_remove_flag(s_card, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_card);
}

static void hide_card(void)
{
    peek_clear();
    s_flow = FLOW_NONE;
    s_len = 0;
    memset(s_entry, 0, sizeof(s_entry));
    memset(s_first, 0, sizeof(s_first));
    lv_obj_add_flag(s_card, LV_OBJ_FLAG_HIDDEN);
}

static void entry_done(void)
{
    switch (s_flow) {
    case FLOW_UNLOCK:
    case FLOW_CUR_CHANGE:
    case FLOW_CUR_OFF: {
        muse_pin_result_t r = muse_pin_verify(s_entry);
        if (r == MUSE_PIN_RIGHT) {
            if (s_flow == FLOW_UNLOCK) hide_card();
            else if (s_flow == FLOW_CUR_CHANGE) show_flow(FLOW_NEW_1, "New PIN");
            else {
                muse_pin_disable();
                hide_card();
            }
        } else if (r == MUSE_PIN_WAITING || r == MUSE_PIN_WAIT) {
            s_len = 0;
            draw_dots();
            /* The tick writes the countdown into the message. */
        } else {
            s_len = 0;
            draw_dots();
            set_msg("Wrong PIN");
        }
        break;
    }
    case FLOW_SETUP_1:
    case FLOW_NEW_1:
        memcpy(s_first, s_entry, sizeof(s_first));
        show_flow(s_flow == FLOW_SETUP_1 ? FLOW_SETUP_2 : FLOW_NEW_2, "PIN again");
        break;
    case FLOW_SETUP_2:
    case FLOW_NEW_2:
        if (strcmp(s_first, s_entry) == 0) {
            if (muse_pin_set(s_entry)) hide_card();
            else set_msg("Could not save PIN");
        } else {
            show_flow(s_flow == FLOW_SETUP_2 ? FLOW_SETUP_1 : FLOW_NEW_1,
                      s_flow == FLOW_SETUP_2 ? "Set a PIN" : "New PIN");
            set_msg("PINs did not match");
        }
        break;
    default:
        break;
    }
    memset(s_entry, 0, sizeof(s_entry));
    if (s_flow != FLOW_NONE) s_len = 0;
}

static void on_key(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED) return;
    uint32_t id = lv_buttonmatrix_get_selected_button(s_keys);
    const char *txt = lv_buttonmatrix_get_button_text(s_keys, id);
    if (!txt || s_flow == FLOW_NONE || s_flow == FLOW_MENU) return;
    if (muse_pin_wait_left_ms() > 0
        && (s_flow == FLOW_UNLOCK || s_flow == FLOW_CUR_CHANGE || s_flow == FLOW_CUR_OFF)) {
        return; /* a wait is running: no entry */
    }
    if (txt[0] >= '0' && txt[0] <= '9') {
        if (s_len < MUSE_PIN_DIGITS) {
            s_entry[s_len++] = txt[0];
            s_entry[s_len] = 0;
            set_msg("");
            peek_digit();
            draw_dots();
            if (s_len == MUSE_PIN_DIGITS) entry_done();
        }
    } else if (txt[0] == '<') {
        peek_clear();
        if (s_len > 0) {
            s_entry[--s_len] = 0;
            draw_dots();
        }
    } else if (txt[0] == 'C') {
        peek_clear();
        if (s_flow == FLOW_UNLOCK || s_flow == FLOW_SETUP_1 || s_flow == FLOW_SETUP_2) {
            s_len = 0; /* no way out of the boot lock / setup */
            s_entry[0] = 0;
            draw_dots();
        } else {
            hide_card(); /* a settings flow: cancel */
        }
    }
}

static void on_menu_btn(lv_event_t *e)
{
    const char *what = lv_event_get_user_data(e);
    if (strcmp(what, "change") == 0) show_flow(FLOW_CUR_CHANGE, "Current PIN");
    else if (strcmp(what, "off") == 0) show_flow(FLOW_CUR_OFF, "Current PIN");
    else hide_card();
}

static lv_obj_t *menu_button(const char *text, const char *what, int width)
{
    lv_obj_t *b = lv_button_create(s_menu);
    lv_obj_set_size(b, width, s_h >= 400 ? 64 : 40);
    lv_obj_add_event_cb(b, on_menu_btn, LV_EVENT_CLICKED, (void *)what);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    return b;
}

void muse_pin_ui_build(int w, int h, bool round)
{
    s_w = w;
    s_h = h;
    int short_side = w < h ? w : h;
    /* Round panels: keep everything inside the inscribed square
     * (side = diameter / sqrt(2) ~= 0.707 * diameter). The keypad
     * takes nearly the whole box; title/dots/msg sit above it, so
     * key_h leaves just enough room for those three lines. */
    int box = round ? (int)(short_side * 0.70f) : short_side;
    int key_w = round ? box * 98 / 100 : w - 12;
    int key_h = round ? box * 64 / 100 : h - 76;
    const lv_font_t *title_font = short_side >= 400 ? &lv_font_montserrat_28 : &lv_font_montserrat_20;
    const lv_font_t *key_font = &lv_font_montserrat_28;
    const lv_font_t *msg_font = short_side >= 400 ? &lv_font_montserrat_20 : &lv_font_montserrat_14;

    s_card = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_card);
    lv_obj_set_size(s_card, w, h);
    lv_obj_set_pos(s_card, 0, 0);
    lv_obj_set_style_bg_color(s_card, lv_color_hex(0x14101f), 0);
    lv_obj_set_style_bg_opa(s_card, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_card, LV_OBJ_FLAG_CLICKABLE); /* swallow touches under the lock */
    lv_obj_remove_flag(s_card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(s_card, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_card, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_card, short_side >= 400 ? 8 : 2, 0);

    s_title = lv_label_create(s_card);
    lv_obj_set_style_text_font(s_title, title_font, 0);
    lv_obj_set_style_text_color(s_title, lv_color_hex(0xf2eefc), 0);
    lv_label_set_text(s_title, "Enter PIN");

    s_dots = lv_label_create(s_card);
    lv_obj_set_style_text_font(s_dots, title_font, 0);
    lv_obj_set_style_text_color(s_dots, lv_color_hex(0xb79cff), 0);
    lv_label_set_text(s_dots, "- - - - - -");

    s_msg = lv_label_create(s_card);
    lv_obj_set_style_text_font(s_msg, msg_font, 0);
    lv_obj_set_style_text_color(s_msg, lv_color_hex(0xff9c9c), 0);
    lv_label_set_text(s_msg, "");

    /* Reserve one line for the message so the keypad does not jump
     * when "Wrong PIN" / the wait countdown appears. */
    lv_obj_set_height(s_msg, short_side >= 400 ? 24 : 18);

    s_keys = lv_buttonmatrix_create(s_card);
    lv_buttonmatrix_set_map(s_keys, KEY_MAP);
    lv_obj_set_size(s_keys, key_w, key_h);
    /* Wide gaps between keys and a strong pressed highlight, so a
     * fingertip lands on one key and sees which one it hit. */
    int gap = short_side >= 400 ? 12 : 10;
    lv_obj_set_style_pad_all(s_keys, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_row(s_keys, gap, LV_PART_MAIN);
    lv_obj_set_style_pad_column(s_keys, gap, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_keys, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(s_keys, 0, LV_PART_MAIN);
    lv_obj_set_style_text_font(s_keys, key_font, LV_PART_ITEMS);
    lv_obj_set_style_bg_color(s_keys, lv_color_hex(0x2c2745), LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(s_keys, LV_OPA_COVER, LV_PART_ITEMS);
    lv_obj_set_style_text_color(s_keys, lv_color_hex(0xf2eefc), LV_PART_ITEMS);
    lv_obj_set_style_radius(s_keys, 10, LV_PART_ITEMS);
    lv_obj_set_style_border_width(s_keys, 1, LV_PART_ITEMS);
    lv_obj_set_style_border_color(s_keys, lv_color_hex(0x554d80), LV_PART_ITEMS);
    lv_obj_set_style_bg_color(s_keys, lv_color_hex(0x7c5cff),
                              LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_set_style_text_color(s_keys, lv_color_hex(0xffffff),
                                LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_set_style_border_color(s_keys, lv_color_hex(0xb79cff),
                                  LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_add_event_cb(s_keys, on_key, LV_EVENT_VALUE_CHANGED, NULL);

    s_menu = lv_obj_create(s_card);
    lv_obj_remove_style_all(s_menu);
    lv_obj_set_size(s_menu, key_w, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_menu, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_menu, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_menu, 12, 0);
    lv_obj_remove_flag(s_menu, LV_OBJ_FLAG_SCROLLABLE);
    menu_button("Change PIN", "change", key_w);
    menu_button("Turn PIN off", "off", key_w);
    menu_button("Cancel", "cancel", key_w);

    lv_obj_add_flag(s_card, LV_OBJ_FLAG_HIDDEN);
}

void muse_pin_ui_open_settings(void)
{
    if (!s_card || muse_pin_locked()) return;
    if (!muse_pin_is_set()) show_flow(FLOW_SETUP_1, "Set a PIN");
    else show_flow(FLOW_MENU, "PIN lock");
}

bool muse_pin_ui_covering(void)
{
    return s_card && !lv_obj_has_flag(s_card, LV_OBJ_FLAG_HIDDEN);
}

void muse_pin_ui_tick(void)
{
    if (!s_card) return;
    if (muse_pin_locked()) {
        if (s_flow == FLOW_NONE) {
            if (muse_pin_unreadable()) show_flow(FLOW_UNLOCK, "PIN unavailable");
            else if (!muse_pin_is_set()) show_flow(FLOW_SETUP_1, "Set a PIN");
            else show_flow(FLOW_UNLOCK, "Enter PIN");
        }
        lv_obj_move_foreground(s_card); /* over face, captions, settings */
        int64_t wait = muse_pin_wait_left_ms();
        if (wait > 0 && s_flow == FLOW_UNLOCK) {
            char buf[48];
            snprintf(buf, sizeof(buf), "Wait %lld s", (long long)((wait + 999) / 1000));
            if (strcmp(lv_label_get_text(s_msg), buf) != 0) set_msg(buf);
        } else if (wait == 0 && s_flow == FLOW_UNLOCK
                   && strncmp(lv_label_get_text(s_msg), "Wait ", 5) == 0) {
            set_msg("");
        }
    } else if (s_flow == FLOW_UNLOCK || s_flow == FLOW_SETUP_1 || s_flow == FLOW_SETUP_2) {
        hide_card(); /* unlocked (or set) elsewhere */
    }
}
