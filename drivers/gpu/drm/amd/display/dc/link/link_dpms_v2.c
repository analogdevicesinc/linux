/*
 * Copyright 2026 Advanced Micro Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: AMD
 *
 */

#include "dc/link/link_dpms_v2.h"

#include "dc/inc/core_types.h"
#include "dc/inc/link_tx.h"

// TODO: This should be moved to dc_update_state_prepare
static void link_dpms_ctx_init(struct link_dpms_ctx *dpms_ctx,
			  struct pipe_ctx *pipe_ctx)
{
	dpms_ctx->link_config = pipe_ctx->link_config;

	// TODO: Implement
	dpms_ctx->stream_descriptor = (struct link_dpms_stream_descriptor){
		.dummy = 0,
	};
}

enum dc_status link_set_dpms_off_v2(struct pipe_ctx *pipe_ctx)
{
	struct dc_link *link = pipe_ctx->stream->link;

	link_dpms_ctx_init(link->dpms_ctx, pipe_ctx);

	// TODO: Implement
	ASSERT(false);
	return DC_ERROR_UNEXPECTED;
}

enum dc_status link_set_dpms_on_v2(struct dc_state *state,
				   struct pipe_ctx *pipe_ctx)
{
	struct dc_link *link = pipe_ctx->stream->link;

	link_dpms_ctx_init(link->dpms_ctx, pipe_ctx);

	// TODO: Implement
	(void)state;
	ASSERT(false);
	return DC_ERROR_UNEXPECTED;
}
