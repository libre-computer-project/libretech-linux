// SPDX-License-Identifier: GPL-2.0+
/* fakekey.c
 * Functions for simulating key presses.
 *
 * Copyright (C) 2010 the Speakup Team
 */
#include <linux/types.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/input.h>

#include "speakup.h"

#define PRESSED 1
#define RELEASED 0

/* The task that reports the fake key, NULL when none does */
static struct task_struct *reporting_task;
static DEFINE_SPINLOCK(reporting_lock);

static struct input_dev *virt_keyboard;

int speakup_add_virtual_keyboard(void)
{
	int err;

	virt_keyboard = input_allocate_device();

	if (!virt_keyboard)
		return -ENOMEM;

	virt_keyboard->name = "Speakup";
	virt_keyboard->id.bustype = BUS_VIRTUAL;
	virt_keyboard->phys = "speakup/input0";
	virt_keyboard->dev.parent = NULL;

	__set_bit(EV_KEY, virt_keyboard->evbit);
	__set_bit(KEY_DOWN, virt_keyboard->keybit);

	err = input_register_device(virt_keyboard);
	if (err) {
		input_free_device(virt_keyboard);
		virt_keyboard = NULL;
	}

	return err;
}

void speakup_remove_virtual_keyboard(void)
{
	if (virt_keyboard) {
		input_unregister_device(virt_keyboard);
		virt_keyboard = NULL;
	}
}

/*
 * Send a simulated down-arrow to the application.
 */
void speakup_fake_down_arrow(void)
{
	unsigned long flags;

	/*
	 * An interrupt handler that reports a real key must not run as this
	 * task. The lock keeps interrupts off, or, with PREEMPT_RT, such a
	 * handler is a thread of its own.
	 */
	spin_lock_irqsave(&reporting_lock, flags);

	WRITE_ONCE(reporting_task, current);
	input_report_key(virt_keyboard, KEY_DOWN, PRESSED);
	input_report_key(virt_keyboard, KEY_DOWN, RELEASED);
	input_sync(virt_keyboard);
	WRITE_ONCE(reporting_task, NULL);

	spin_unlock_irqrestore(&reporting_lock, flags);
}

/*
 * Are we handling a simulated key press of the current task?
 * Returns a boolean.
 */
bool speakup_fake_key_pressed(void)
{
	return READ_ONCE(reporting_task) == current;
}
