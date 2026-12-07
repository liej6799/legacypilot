package com.legacypilot.control

import android.view.LayoutInflater
import android.view.ViewGroup
import androidx.core.content.ContextCompat
import androidx.recyclerview.widget.RecyclerView
import com.legacypilot.control.databinding.ItemLogLineBinding

class LogAdapter : RecyclerView.Adapter<LogAdapter.LogViewHolder>() {

    companion object {
        const val MAX_LINES = 1000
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
    }
}
