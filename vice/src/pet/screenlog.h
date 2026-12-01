/*
 * screenlog.h - PET screen as text, for tests without a screenshot.
 */
#ifndef VICE_PET_SCREENLOG_H
#define VICE_PET_SCREENLOG_H

int screenlog_cmdline_options_init(void);
void screenlog_init(void);
void screenlog_frame(void);
void screenlog_shutdown(void);

#endif
