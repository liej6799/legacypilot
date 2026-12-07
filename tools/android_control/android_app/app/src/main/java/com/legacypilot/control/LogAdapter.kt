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

class LogAdapter(context: Context) : RecyclerView.Adapter<LogAdapter.LogViewHolder>() {

    companion object {
        const val MAX_LINES = 1000
        private val ANSI_REGEX = Regex("\u001B\\[([0-9;]*)([A-Za-z])")
    }

    private val colorRed = ContextCompat.getColor(context, R.color.status_red)
    private val colorGreen = ContextCompat.getColor(context, R.color.status_green)
    private val colorAmber = ContextCompat.getColor(context, R.color.status_amber)
    private val colorBlue = ContextCompat.getColor(context, R.color.accent_blue)
    private val colorPrimary = ContextCompat.getColor(context, R.color.text_primary)
    private val colorSecondary = ContextCompat.getColor(context, R.color.text_secondary)

    private val lines = ArrayDeque<CharSequence>(MAX_LINES)

    fun replaceAll(rawLines: List<String>) {
        lines.clear()
        val start = maxOf(0, rawLines.size - MAX_LINES)
        for (i in start until rawLines.size) {
            lines.addLast(formatLine(rawLines[i]))
        }
        notifyDataSetChanged()
    }

    fun appendLines(rawLines: List<String>) {
        if (rawLines.isEmpty()) return
        val incoming = if (rawLines.size > MAX_LINES) {
            rawLines.subList(rawLines.size - MAX_LINES, rawLines.size)
        } else {
            rawLines
        }
        val overflow = (lines.size + incoming.size) - MAX_LINES
        if (overflow > 0) {
            val drop = minOf(overflow, lines.size)
            repeat(drop) { lines.removeFirst() }
            notifyItemRangeRemoved(0, drop)
        }
        val insertStart = lines.size
        for (raw in incoming) {
            lines.addLast(formatLine(raw))
        }
        notifyItemRangeInserted(insertStart, incoming.size)
    }

    fun clear() {
        if (lines.isEmpty()) return
        val oldSize = lines.size
        lines.clear()
        notifyItemRangeRemoved(0, oldSize)
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): LogViewHolder {
        val binding = ItemLogLineBinding.inflate(LayoutInflater.from(parent.context), parent, false)
        return LogViewHolder(binding)
    }

    override fun onBindViewHolder(holder: LogViewHolder, position: Int) {
        holder.bind(lines[position], colorSecondary)
    }

    override fun getItemCount(): Int = lines.size

    private fun formatLine(raw: String): CharSequence {
        if (raw.contains('\u001B')) {
            return parseAnsi(raw)
        }
        val lower = raw.lowercase()
        val color = when {
            "error" in lower || "traceback" in lower || "exception" in lower || "fatal" in lower -> colorRed
            "warn" in lower -> colorAmber
            "starting legacypilot" in lower || "started" in lower -> colorGreen
            else -> return raw
        }
        return SpannableStringBuilder(raw).apply {
            setSpan(ForegroundColorSpan(color), 0, length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
        }
    }

    private fun parseAnsi(raw: String): CharSequence {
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
                builder.setSpan(ForegroundColorSpan(color), start, end, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
            }
            if (isBold) {
                builder.setSpan(StyleSpan(Typeface.BOLD), start, end, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
            }
        }

        for (match in ANSI_REGEX.findAll(raw)) {
            appendSegment(raw.substring(lastIdx, match.range.first))
            lastIdx = match.range.last + 1

            if (match.groupValues[2] != "m") continue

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
                    31, 91 -> currentColor = colorRed
                    32, 92 -> currentColor = colorGreen
                    33, 93 -> currentColor = colorAmber
                    34, 36, 94, 96 -> currentColor = colorBlue
                    37, 97 -> currentColor = colorPrimary
                    39 -> currentColor = null
                }
            }
        }

        if (lastIdx < raw.length) {
            appendSegment(raw.substring(lastIdx))
        }
        return builder
    }

    class LogViewHolder(
        private val binding: ItemLogLineBinding,
    ) : RecyclerView.ViewHolder(binding.root) {

        fun bind(formattedLine: CharSequence, defaultColor: Int) {
            binding.tvLogLine.setTextColor(defaultColor)
            binding.tvLogLine.text = formattedLine
        }
    }
}
