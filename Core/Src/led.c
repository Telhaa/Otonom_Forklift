/*
 * led.c
 *
 *  Created on: Aug 27, 2026
 *      Author: osama
 */

#include "led.h"
#include <math.h>
#include "stdbool.h"

#define USE_BRIGHTNESS 1
#define pi 3.14159265f
#define RESET_SLOTS 50
#define PWM_DATA_SIZE ((24 * MAX_LED) + RESET_SLOTS)

extern TIM_HandleTypeDef htim8;
/* Mission states, mirrors the ROS 2 msg */
typedef enum {
	ROBOT_BEKLEME = 0, // goreve hazir bekleme
	ROBOT_GOREV_ISLENIYOR = 1, // gorev alindi, isleniyor
	ROBOT_YUKSUZ_HAREKET = 2, // gorev alindi, yuksuz hareket
	ROBOT_YUKLU_HAREKET = 3, // gorev alindi, yuklu hareket
	ROBOT_PLC_BEKLENIYOR = 4, // PLC komutu bekleniyor
	ROBOT_DONUS = 5, // gorev tamamlandi, baslangic noktasina donus
	ROBOT_HATA = 6, // hata durumu
	ROBOT_ACIL_STOP = 7  // acil stop
} RobotState_t;

static uint8_t LED_Data[MAX_LED][4];
static uint8_t LED_Mod[MAX_LED][4];
volatile bool datasentflag = true;
static uint32_t pwmData[PWM_DATA_SIZE];
static volatile uint8_t mission_state_ = ROBOT_BEKLEME;

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Channel == LED_TIM_ACTIVE_CHANNEL) {
		HAL_TIM_PWM_Stop_DMA(htim, LED_TIM_CHANNEL);
		datasentflag = true;
	}
}

void Set_LED(int LEDnum, int Red, int Green, int Blue) {
	LED_Data[LEDnum][0] = LEDnum;
	LED_Data[LEDnum][1] = Blue;
	LED_Data[LEDnum][2] = Red;
	LED_Data[LEDnum][3] = Green;
}

void Set_Brightness(int LEDnum, int brightness) {
#if USE_BRIGHTNESS
	if (brightness > MAX_BRIGHTNESS)
		brightness = MAX_BRIGHTNESS;

	LED_Mod[LEDnum][0] = LED_Data[LEDnum][0];
	for (int j = 1; j < 4; j++) {
		float angle = 90 - brightness;
		angle = angle * pi / 180;
		LED_Mod[LEDnum][j] = (LED_Data[LEDnum][j]) / (tanf(angle) + 0.001f);
	}
#endif
}

void WS2811_Send(TIM_HandleTypeDef *htim, uint32_t Channel) {
	if (!datasentflag)
		return;
	datasentflag = false;
	uint32_t indx = 0;
	uint32_t color;

	for (int i = 0; i < MAX_LED; i++) {
		color = ((uint32_t) LED_Mod[i][1] << 16)
				| ((uint32_t) LED_Mod[i][2] << 8) | (uint32_t) LED_Mod[i][3];

		for (int k = 23; k >= 0; k--) {
			pwmData[indx++] = (color & (1 << k)) ? 134 : 50;
		}
	}
	for (int i = 0; i < RESET_SLOTS; i++) {
		pwmData[indx++] = 0;
	}

	HAL_TIM_PWM_Start_DMA(htim, Channel, (uint32_t*) pwmData, indx);
}

void update_state(uint8_t mission_state) {
	mission_state_ = mission_state;
}

static void LED_SetAll(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
	for (int i = 0; i < MAX_LED; i++) {
		Set_LED(i, r, g, b);
		Set_Brightness(i, brightness);
	}
}

static void LED_Clear(void) {
	LED_SetAll(0, 0, 0, 0);
}

/* Cheap xorshift PRNG seeded from HAL_GetTick() — keeps us off <stdlib.h>/rand() */
static uint32_t LED_Rand(void) {
	static uint32_t state = 0;
	if (state == 0)
		state = HAL_GetTick() | 1u;
	state ^= state << 13;
	state ^= state >> 17;
	state ^= state << 5;
	return state;
}

/* Same tail-fade math as LED_Comet, but doesn't clear the strip first —
 * lets you draw more than one comet in the same frame */
static void LED_Comet_Draw(uint8_t r, uint8_t g, uint8_t b, uint8_t max_bright,
		int head, int tail_len, bool wrap) {
	for (int t = 0; t < tail_len; t++) {
		int idx = head - t;
		if (wrap) {
			idx = ((idx % MAX_LED) + MAX_LED) % MAX_LED;
		} else if (idx < 0 || idx >= MAX_LED) {
			continue;
		}
		uint8_t lvl = (uint8_t) (max_bright * (1.0f - (float) t / tail_len));
		Set_LED(idx, r, g, b);
		Set_Brightness(idx, lvl);
	}
}

#define MAX_RIPPLES         4
#define RIPPLE_SPEED_LPS    10.0f   /* ripple expansion speed, LEDs/sec */
#define RIPPLE_RING_WIDTH   2.5f    /* ring thickness, in LEDs */
#define RIPPLE_LIFETIME_MS  700

typedef struct {
	int origin;
	uint32_t start_time;
	bool active;
} LED_Ripple_t;

static LED_Ripple_t ripples[MAX_RIPPLES];

/* HSV -> RGB, h in [0,360), s/v in [0,1] — used for the rainbow wave */
static void LED_HSVtoRGB(float h, float s, float v, uint8_t *r, uint8_t *g,
		uint8_t *b) {
	float c = v * s;
	float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
	float m = v - c;
	float rp, gp, bp;
	if (h < 60) {
		rp = c;
		gp = x;
		bp = 0;
	} else if (h < 120) {
		rp = x;
		gp = c;
		bp = 0;
	} else if (h < 180) {
		rp = 0;
		gp = c;
		bp = x;
	} else if (h < 240) {
		rp = 0;
		gp = x;
		bp = c;
	} else if (h < 300) {
		rp = x;
		gp = 0;
		bp = c;
	} else {
		rp = c;
		gp = 0;
		bp = x;
	}
	*r = (uint8_t) ((rp + m) * 255);
	*g = (uint8_t) ((gp + m) * 255);
	*b = (uint8_t) ((bp + m) * 255);
}

static void LED_SpawnRipple(int origin, uint32_t now) {
	int victim = 0;
	uint32_t oldest = 0xFFFFFFFFu;
	for (int i = 0; i < MAX_RIPPLES; i++) {
		if (!ripples[i].active) {
			victim = i;
			break;
		}
		if (ripples[i].start_time < oldest) {
			oldest = ripples[i].start_time;
			victim = i;
		}
	}
	ripples[victim].origin = origin;
	ripples[victim].start_time = now;
	ripples[victim].active = true;
}

/* Renders all active ripples in one solid color, compositing overlaps by
 * taking the max brightness contribution per pixel (so two ripples crossing
 * don't wash each other out or double-expose). Caller should LED_Clear()
 * first if pixels outside every ripple should go dark. */
static void LED_DrawRipples(uint32_t now, uint8_t r, uint8_t g, uint8_t b) {
	static uint8_t buf[MAX_LED];
	for (int i = 0; i < MAX_LED; i++)
		buf[i] = 0;

	for (int i = 0; i < MAX_RIPPLES; i++) {
		if (!ripples[i].active)
			continue;
		uint32_t age = now - ripples[i].start_time;
		if (age > RIPPLE_LIFETIME_MS) {
			ripples[i].active = false;
			continue;
		}

		float radius = RIPPLE_SPEED_LPS * (age / 1000.0f);
		float fade = 1.0f - ((float) age / RIPPLE_LIFETIME_MS);

		for (int led = 0; led < MAX_LED; led++) {
			float dist = fabsf((float) (led - ripples[i].origin));
			float ring_dist = fabsf(dist - radius);
			if (ring_dist < RIPPLE_RING_WIDTH) {
				float intensity = (1.0f - ring_dist / RIPPLE_RING_WIDTH) * fade;
				uint8_t bright = (uint8_t) (intensity * MAX_BRIGHTNESS);
				if (bright > buf[led])
					buf[led] = bright;
			}
		}
	}

	for (int led = 0; led < MAX_LED; led++) {
		if (buf[led] > 0) {
			Set_LED(led, r, g, b);
			Set_Brightness(led, buf[led]);
		}
	}
}

void update_leds(void) {
	uint32_t now = HAL_GetTick();

	static uint32_t last_anim_time = 0;
	static int comet_pos = 0;
	static float breath_phase = 0.0f;

	switch (mission_state_) {

	case ROBOT_BEKLEME: {
		/* Idle: full rainbow wave rotating along the strip, with a slow
		 * overall brightness breathing on top — "alive and ready" */
		static float rainbow_offset = 0.0f;
		if (now - last_anim_time > 20) {
			last_anim_time = now;
			rainbow_offset += 1.2f;
			if (rainbow_offset >= 360.0f)
				rainbow_offset -= 360.0f;
			breath_phase += 0.03f;
			if (breath_phase > 2.0f * pi)
				breath_phase -= 2.0f * pi;
		}
		float breath = 0.55f + 0.45f * (sinf(breath_phase) * 0.5f + 0.5f);
		for (int i = 0; i < MAX_LED; i++) {
			float hue = fmodf(rainbow_offset + (i * (360.0f / MAX_LED)),
					360.0f);
			uint8_t r, g, b;
			LED_HSVtoRGB(hue, 1.0f, 1.0f, &r, &g, &b);
			Set_LED(i, r, g, b);
			Set_Brightness(i, (uint8_t) (breath * MAX_BRIGHTNESS));
		}
		break;
	}

	case ROBOT_GOREV_ISLENIYOR: {
		/* Task received, thinking: a single comet bounces back and forth
		 * across the strip like a KITT scanner — a distinct "processing" feel */
		static int scan_pos = 0;
		static int scan_dir = 1;
		if (now - last_anim_time > 35) {
			last_anim_time = now;
			scan_pos += scan_dir;
			if (scan_pos >= MAX_LED - 1) {
				scan_pos = MAX_LED - 1;
				scan_dir = -1;
			} else if (scan_pos <= 0) {
				scan_pos = 0;
				scan_dir = 1;
			}
		}
		LED_Clear();
		LED_Comet_Draw(255, 200, 0, MAX_BRIGHTNESS, scan_pos, 4, false);
		break;
	}

	case ROBOT_YUKSUZ_HAREKET: {
		/* Unloaded movement: light and fluid — a chain of water-drop ripples
		 * "flowing" down the strip in the direction of travel */
		static uint32_t last_drop_time = 0;
		static int drop_pos = 0;
		if (now - last_drop_time > 180) {
			last_drop_time = now;
			LED_SpawnRipple(drop_pos, now);
			drop_pos = (drop_pos + 1) % MAX_LED;
		}
		LED_Clear();
		LED_DrawRipples(now, 40, 200, 255); /* cyan-ish, reads as "water" */
		break;
	}

	case ROBOT_YUKLU_HAREKET: {
		/* Loaded movement: a convoy of evenly-spaced pulsing dots moves
		 * together along the strip — reads as "carrying something heavy",
		 * structurally different from a single flowing comet */
		static float convoy_offset = 0.0f;
		static float load_breath = 0.0f;
		const int n_dots = 3;
		const int spacing = MAX_LED / n_dots;

		if (now - last_anim_time > 55) {
			last_anim_time = now;
			convoy_offset += 1.0f;
			if (convoy_offset >= MAX_LED)
				convoy_offset -= MAX_LED;
			load_breath += 0.15f;
			if (load_breath > 2.0f * pi)
				load_breath -= 2.0f * pi;
		}

		uint8_t pulse_b = (uint8_t) ((0.55f
				+ 0.45f * (sinf(load_breath) * 0.5f + 0.5f)) * MAX_BRIGHTNESS);

		LED_Clear();
		for (int d = 0; d < n_dots; d++) {
			int pos = ((int) convoy_offset + d * spacing) % MAX_LED;
			Set_LED(pos, 255, 120, 0);
			Set_Brightness(pos, pulse_b);
		}
		break;
	}
	case ROBOT_PLC_BEKLENIYOR: {
		/* Waiting on PLC: a "heartbeat" — lub-dub, pause — a patient,
		 * organic rhythm instead of a flat on/off blink */
		static uint8_t hb_step = 0;
		static const uint16_t hb_durations[4] = { 90, 120, 60, 500 };
		if (now - last_anim_time > hb_durations[hb_step]) {
			last_anim_time = now;
			hb_step = (hb_step + 1) % 4;
		}
		bool on = (hb_step == 0) || (hb_step == 2);
		if (on)
			LED_SetAll(0, 255, 255, MAX_BRIGHTNESS);
		else
			LED_Clear();
		break;
	}

	case ROBOT_DONUS: {
		/* Returning to start: two purple comets launch from each end of the
		 * strip and converge in the middle, then reset — "coming home" */
		static int converge_phase = 0;
		if (now - last_anim_time > 40) {
			last_anim_time = now;
			converge_phase++;
			if (converge_phase > MAX_LED / 2)
				converge_phase = 0;
		}
		LED_Clear();
		const int tail_len = 3;
		for (int t = 0; t < tail_len; t++) {
			int idx_a = converge_phase - t;
			int idx_b = (MAX_LED - 1 - converge_phase) + t;
			uint8_t lvl = (uint8_t) (MAX_BRIGHTNESS
					* (1.0f - (float) t / tail_len));
			if (idx_a >= 0 && idx_a < MAX_LED) {
				Set_LED(idx_a, 160, 0, 255);
				Set_Brightness(idx_a, lvl);
			}
			if (idx_b >= 0 && idx_b < MAX_LED) {
				Set_LED(idx_b, 160, 0, 255);
				Set_Brightness(idx_b, lvl);
			}
		}
		break;
	}

	case ROBOT_HATA: {
		/* Fault: blink red 5 times, then one breathing red cycle, then repeat */
		typedef enum {
			HATA_BLINK, HATA_BREATHE
		} HataPhase_t;
		static HataPhase_t hata_phase = HATA_BLINK;
		static int blink_count = 0;
		static bool blink_on = false;
		static float hata_breath = 0.0f;

		if (hata_phase == HATA_BLINK) {
			if (now - last_anim_time > 150) {
				last_anim_time = now;
				blink_on = !blink_on;
				if (!blink_on)
					blink_count++;   // count a full on->off as one blink
			}
			if (blink_on)
				LED_SetAll(255, 0, 0, MAX_BRIGHTNESS);
			else
				LED_Clear();

			if (blink_count >= 5) {
				blink_count = 0;
				blink_on = false;
				hata_breath = 0.0f;
				hata_phase = HATA_BREATHE;
			}
		} else { // HATA_BREATHE
			if (now - last_anim_time > 20) {
				last_anim_time = now;
				hata_breath += 0.05f;
			}
			uint8_t b = (uint8_t) ((sinf(hata_breath) * 0.5f + 0.5f)
					* MAX_BRIGHTNESS);
			LED_SetAll(255, 0, 0, b);

			if (hata_breath >= 2.0f * pi) {
				hata_phase = HATA_BLINK;
			}
		}
		break;
	}

	case ROBOT_ACIL_STOP: {
		/* Emergency stop: two red beacons sweep the strip back and forth,
		 * mirrored — police-light style — punctuated by a full-strip white
		 * flash. Most urgent animation on the robot. */
		static float sweep_pos = 0.0f;
		static int sweep_dir = 1;
		static uint32_t last_flash_time = 0;
		static bool full_flash = false;

		if (now - last_anim_time > 12) {
			last_anim_time = now;
			sweep_pos += sweep_dir * 0.9f;
			if (sweep_pos >= MAX_LED - 1) {
				sweep_pos = MAX_LED - 1;
				sweep_dir = -1;
			} else if (sweep_pos <= 0) {
				sweep_pos = 0;
				sweep_dir = 1;
			}
		}

		if (!full_flash && now - last_flash_time > 700) {
			last_flash_time = now;
			full_flash = true;
		}

		if (full_flash) {
			LED_SetAll(255, 255, 255, MAX_BRIGHTNESS);
			if (now - last_flash_time > 80) {
				full_flash = false;
			}
		} else {
			LED_Clear();
			int head = (int) sweep_pos;
			int head_mirror = MAX_LED - 1 - head;
			LED_Comet_Draw(255, 0, 0, MAX_BRIGHTNESS, head, 4, false);
			LED_Comet_Draw(255, 0, 0, MAX_BRIGHTNESS, head_mirror, 4, false);
		}
		break;
	}

	default:
		LED_Clear();
		break;
	}

	WS2811_Send(&htim8, LED_TIM_CHANNEL);
}
