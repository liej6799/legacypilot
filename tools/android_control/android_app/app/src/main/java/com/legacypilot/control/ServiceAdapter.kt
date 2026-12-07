package com.legacypilot.control

import android.content.res.ColorStateList
import android.view.LayoutInflater
import android.view.ViewGroup
import androidx.core.content.ContextCompat
import androidx.recyclerview.widget.DiffUtil
import androidx.recyclerview.widget.ListAdapter
import androidx.recyclerview.widget.RecyclerView
import com.legacypilot.control.databinding.ItemServiceBinding

class ServiceAdapter : ListAdapter<ServiceState, ServiceAdapter.ServiceViewHolder>(DiffCallback) {

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): ServiceViewHolder {
        val binding = ItemServiceBinding.inflate(LayoutInflater.from(parent.context), parent, false)
        return ServiceViewHolder(binding)
    }

    override fun onBindViewHolder(holder: ServiceViewHolder, position: Int) {
        holder.bind(getItem(position))
    }

    class ServiceViewHolder(
        private val binding: ItemServiceBinding,
    ) : RecyclerView.ViewHolder(binding.root) {

        fun bind(item: ServiceState) {
            val ctx = binding.root.context
            binding.tvServiceName.text = item.name

            val (pillText, fgColorRes, bgColorRes, dotColorRes) = when {
                item.running -> Quad(
                    "RUNNING",
                    R.color.status_green,
                    R.color.status_green_bg,
                    R.color.status_green,
                )
                item.shouldBeRunning && item.exitCode != 0 -> Quad(
                    "CRASHED (${item.exitCode})",
                    R.color.status_red,
                    R.color.status_red_bg,
                    R.color.status_red,
                )
                item.shouldBeRunning -> Quad(
                    "EXPECTED",
                    R.color.status_amber,
                    R.color.status_amber_bg,
                    R.color.status_amber,
                )
                else -> Quad(
                    "STOPPED",
                    R.color.status_gray,
                    R.color.status_gray_bg,
                    R.color.status_gray,
                )
            }

            val metaParts = mutableListOf<String>()
            if (item.pid > 0) {
                metaParts.add("PID ${item.pid}")
            }
            if (item.shouldBeRunning) {
                metaParts.add("enabled")
            } else {
                metaParts.add("idle")
            }
            if (item.exitCode != 0 && !item.running) {
                metaParts.add("exit ${item.exitCode}")
            }
            binding.tvServiceMeta.text = metaParts.joinToString(" • ")

            val fg = ContextCompat.getColor(ctx, fgColorRes)
            val bg = ContextCompat.getColor(ctx, bgColorRes)
            val dot = ContextCompat.getColor(ctx, dotColorRes)

            binding.tvServicePill.text = pillText
            binding.tvServicePill.setTextColor(fg)
            binding.tvServicePill.backgroundTintList = ColorStateList.valueOf(bg)
            binding.viewDot.backgroundTintList = ColorStateList.valueOf(dot)
        }

        private data class Quad(
            val text: String,
            val fg: Int,
            val bg: Int,
            val dot: Int,
        )
    }

    private object DiffCallback : DiffUtil.ItemCallback<ServiceState>() {
        override fun areItemsTheSame(oldItem: ServiceState, newItem: ServiceState): Boolean =
            oldItem.name == newItem.name

        override fun areContentsTheSame(oldItem: ServiceState, newItem: ServiceState): Boolean =
            oldItem == newItem
    }
}
