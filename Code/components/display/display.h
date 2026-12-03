#pragma once

// stop_label is a static string or NULL while controls are enabled.
void display_start(int position, const char *stop_label, int remembered);
void display_update(int position, const char *stop_label, int remembered);
