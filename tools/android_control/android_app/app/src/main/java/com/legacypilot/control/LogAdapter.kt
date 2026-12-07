package com.legacypilot.control

import android.content.Context
import android.graphics.Typeface
import android.text.SpannableStringBuilder
import android.text.Spanned
import android.text.style.ForegroundColorSpan
import android.text.style.StyleSpan
import android.view.LayoutInflater
import android.view.ViewGroup
import androidx.core.content.ContextCompat
import androidx.recyclerview.widget.RecyclerView
import com.legacypilot.control.databinding.ItemLogLineBinding

class LogAdapter : RecyclerView.Adapter<LogAdapter.LogViewHolder>() {

    companion object {
        const val MAX_LINES = 1000
        private val ANSI_REGEX = Regex("\u001B\\[([0-9;]*)([A-Za-z])")
    }

    private var lines: List<String> = emptyList()

    fun submitLines(newLines: List<String>) {
        val capped = if (newLines.size > MAX_LINES) {
            newLines.subList(newLines.size - MAX_LINES, newLines.size)
        } else {
            newLines
        }
        if (capped == lines) return
        lines = capped
        notifyDataSetChanged()
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): LogViewHolder {
        val binding = ItemLogLineBinding.inflate(LayoutInflater.from(parent.context), parent, false)
        return LogViewHolder(binding)
    }

    override fun onBindViewHolder(holder: LogViewHolder, position: Int) {
        holder.bind(lines[position])
    }

    override fun getItemCount(): Int = lines.size

    class LogViewHolder(
        private val binding: ItemLogLineBinding,
    ) : RecyclerView.ViewHolder(binding.root) {

        fun bind(line: String) {
            val ctx = binding.root.context
            if (line.contains('\u001B')) {
                binding.tvLogLine.setTextColor(ContextCompat.getColor(ctx, R.color.text_secondary))
                binding.tvLogLine.text = parseAnsi(ctx, line)
                return
            }

            binding.tvLogLine.text = line
            val lower = line.lowercase()
            val colorRes = when {
                "error" in lower || "traceback" in lower || "exception" in lower || "fatal" in lower ->
                    R.color.status_red
                "warn" in lower ->
                    R.color.status_amber
                "starting legacypilot" in lower || "started" in lower ->
                    R.color.status_green
                else ->
                    R.color.text_secondary
            }
            binding.tvLogLine.setTextColor(ContextCompat.getColor(ctx, colorRes))
        }

        private fun parseAnsi(ctx: Context, raw: String): CharSequence {
            val builder = SpannableStringBuilder()
            var currentColor: Int? = null
            var isBold = false
            var lastIdx = 0

            fun appendSegment(seg: String) {
                if (seg.isEmpty()) return
                val start = builder.length
                builder.append(seg)
                val end = builder.length
                currentColor?.let { color ->
                    builder.setSpan(
                        ForegroundColorSpan(color),
                        start,
                        end,
                        Spanned.SPAN_EXCLUSIVE_EXCLUSIVE,
                    )
                }
                if (isBold) {
                    builder.setSpan(
                        StyleSpan(Typeface.BOLD),
                        start,
                        end,
                        Spanned.SPAN_EXCLUSIVE_EXCLUSIVE,
                    )
                }
            }

            for (match in ANSI_REGEX.findAll(raw)) {
                appendSegment(raw.substring(lastIdx, match.range.first))
                lastIdx = match.range.last + 1

                val cmd = match.groupValues[2]
                if (cmd != "m") continue

                val paramsStr = match.groupValues[1]
                val codes = if (paramsStr.isEmpty()) {
                    listOf(0)
                } else {
                    paramsStr.split(';').mapNotNull { it.toIntOrNull() }
                }

                for (code in codes) {
                    when (code) {
                        0 -> {
                            currentColor = null
                            isBold = false
                        }
                        1 -> isBold = true
                        22 -> isBold = false
                        31, 91 -> currentColor = ContextCompat.getColor(ctx, R.color.status_red)
                        32, 92 -> currentColor = ContextCompat.getColor(ctx, R.color.status_green)
                        33, 93 -> currentColor = ContextCompat.getColor(ctx, R.color.status_amber)
                        34, 36, 94, 96 -> currentColor = ContextCompat.getColor(ctx, R.color.accent_blue)
                        37, 97 -> currentColor = ContextCompat.getColor(ctx, R.color.text_primary)
                        39 -> currentColor = null
                    }
                }
            }

            if (lastIdx < raw.length) {
                appendSegment(raw.substring(lastIdx))
            }
            return builder
        }
    }
}
